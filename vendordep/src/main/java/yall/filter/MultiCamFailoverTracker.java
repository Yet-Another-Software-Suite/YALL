package yall.filter;

import static org.wpilib.units.Units.Seconds;

import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import org.wpilib.math.estimator.PoseEstimator;
import org.wpilib.units.measure.Time;
import yall.results.VisionPoseEstimate;

/**
 * Allocation-conscious multi-camera frame-timestamp watchdog and pose-fusion failover gate.
 *
 * <p>Tracks each registered camera's latest observed frame timestamp against a configurable
 * disconnect timeout ({@link #DEFAULT_DISCONNECT_TIMEOUT}, {@code 1.5 s} by default), emits
 * edge-triggered online/offline transitions without 50 Hz log spam, gates out pose estimates from
 * offline cameras while continuing pose fusion from surviving cameras, and recovers cleanly when an
 * offline camera resumes delivering fresh frames.
 *
 * <p>All per-camera state is stored in pre-allocated flat arrays sized at construction time so
 * 50-250 Hz periodic evaluations ({@link #recordFrame}, {@link #evaluate}, {@link #acceptEstimate},
 * {@link #fuseSurviving}) perform zero heap allocations in steady state.
 *
 * <pre>{@code
 * MultiCamFailoverTracker tracker =
 *     new MultiCamFailoverTracker("front", "left", "rear")
 *         .withDisconnectTimeout(MultiCamFailoverTracker.DEFAULT_DISCONNECT_TIMEOUT)
 *         .onStateTransition(t -> System.out.println(t.cameraName() + " -> " + t.newState()));
 * }</pre>
 */
public final class MultiCamFailoverTracker {

  /** Default frame-staleness timeout before a camera transitions to {@link CameraState#OFFLINE}. */
  public static final Time DEFAULT_DISCONNECT_TIMEOUT = Seconds.of(1.5);

  /** Default disconnect timeout in seconds ({@code 1.5 s}). */
  public static final double DEFAULT_DISCONNECT_TIMEOUT_SECONDS = 1.5;

  /** Small tolerance (50 ms) for minor clock skew between coprocessor and robot monotonic clocks. */
  private static final double MAX_FUTURE_SKEW_SECONDS = 0.05;

  /** Per-camera connection health state. */
  public enum CameraState {
    /** Camera has registered but has not yet produced a valid frame, and has not timed out. */
    AWAITING_FIRST_FRAME,
    /** Camera has delivered a valid frame within the configured disconnect timeout. */
    ONLINE,
    /** Camera has exceeded the disconnect timeout without a fresh frame. */
    OFFLINE
  }

  /**
   * An edge-triggered camera health transition emitted only when a camera's {@link CameraState}
   * changes.
   *
   * @param cameraIndex Zero-based index of the camera in registration order.
   * @param cameraName Registered name of the camera.
   * @param previousState State prior to the transition.
   * @param newState New state entered at {@code transitionTimestampSeconds}.
   * @param transitionTimestampSeconds Monotonic evaluation timestamp when the transition occurred.
   * @param lastFrameTimestampSeconds Monotonic timestamp of the camera's most recent valid frame,
   *     or {@link Double#NaN} if no frame has ever been observed.
   */
  public record StateTransition(
      int cameraIndex,
      String cameraName,
      CameraState previousState,
      CameraState newState,
      double transitionTimestampSeconds,
      double lastFrameTimestampSeconds) {

    /** Validates non-null fields. */
    public StateTransition {
      Objects.requireNonNull(cameraName, "cameraName must not be null");
      Objects.requireNonNull(previousState, "previousState must not be null");
      Objects.requireNonNull(newState, "newState must not be null");
    }

    /**
     * Whether this transition marks a camera dropping {@link CameraState#OFFLINE}.
     *
     * @return {@code true} if {@code newState == CameraState.OFFLINE}.
     */
    public boolean isDisconnect() {
      return newState == CameraState.OFFLINE;
    }

    /**
     * Whether this transition marks a previously {@link CameraState#OFFLINE} camera recovering to
     * {@link CameraState#ONLINE}.
     *
     * @return {@code true} if {@code previousState == CameraState.OFFLINE} and {@code newState ==
     *     CameraState.ONLINE}.
     */
    public boolean isReconnect() {
      return previousState == CameraState.OFFLINE && newState == CameraState.ONLINE;
    }
  }

  private final String[] cameraNames;
  private final List<String> cameraNamesView;
  private final CameraState[] states;
  private final double[] lastFrameTimestampsSeconds;
  private final double[] referenceTimestampsSeconds;
  private final long[] disconnectCounts;
  private final long[] reconnectCounts;
  private final long[] acceptedEstimateCounts;
  private final long[] droppedEstimateCounts;

  private double disconnectTimeoutSeconds;
  private double bootReferenceSeconds = Double.NaN;
  private Consumer<StateTransition> transitionListener;
  private long totalTransitions;

  /**
   * Creates a tracker for the named cameras using {@link #DEFAULT_DISCONNECT_TIMEOUT} ({@code
   * 1.5 s}).
   *
   * @param cameraNames Distinct, non-blank camera names in registration order (at least one).
   * @throws IllegalArgumentException if {@code cameraNames} is empty, contains blank names, or has
   *     duplicates.
   */
  public MultiCamFailoverTracker(String... cameraNames) {
    this(DEFAULT_DISCONNECT_TIMEOUT_SECONDS, cameraNames);
  }

  /**
   * Creates a tracker for the named cameras with an explicit disconnect timeout.
   *
   * @param disconnectTimeout Disconnect timeout duration (must be finite and positive).
   * @param cameraNames Distinct, non-blank camera names in registration order (at least one).
   */
  public MultiCamFailoverTracker(Time disconnectTimeout, String... cameraNames) {
    this(validateTimeout(disconnectTimeout), cameraNames);
  }

  /**
   * Creates a tracker for a list of camera names with an explicit disconnect timeout.
   *
   * @param disconnectTimeout Disconnect timeout duration (must be finite and positive).
   * @param cameraNames Distinct, non-blank camera names in registration order (at least one).
   */
  public MultiCamFailoverTracker(Time disconnectTimeout, List<String> cameraNames) {
    this(
        validateTimeout(disconnectTimeout),
        Objects.requireNonNull(cameraNames, "cameraNames must not be null")
            .toArray(new String[0]));
  }

  private MultiCamFailoverTracker(double disconnectTimeoutSeconds, String... names) {
    Objects.requireNonNull(names, "cameraNames must not be null");
    if (names.length == 0) {
      throw new IllegalArgumentException("At least one camera name is required");
    }
    this.disconnectTimeoutSeconds = validateTimeoutSeconds(disconnectTimeoutSeconds);

    int n = names.length;
    this.cameraNames = new String[n];
    for (int i = 0; i < n; i++) {
      String candidate = names[i];
      if (candidate == null || candidate.isBlank()) {
        throw new IllegalArgumentException("Camera name at index " + i + " must not be null/blank");
      }
      for (int j = 0; j < i; j++) {
        if (this.cameraNames[j].equals(candidate)) {
          throw new IllegalArgumentException("Duplicate camera name: '" + candidate + "'");
        }
      }
      this.cameraNames[i] = candidate;
    }
    this.cameraNamesView = List.of(this.cameraNames);
    this.states = new CameraState[n];
    this.lastFrameTimestampsSeconds = new double[n];
    this.referenceTimestampsSeconds = new double[n];
    this.disconnectCounts = new long[n];
    this.reconnectCounts = new long[n];
    this.acceptedEstimateCounts = new long[n];
    this.droppedEstimateCounts = new long[n];
    resetAllArrays();
  }

  private static double validateTimeout(Time timeout) {
    Objects.requireNonNull(timeout, "disconnectTimeout must not be null");
    return validateTimeoutSeconds(timeout.in(Seconds));
  }

  private static double validateTimeoutSeconds(double seconds) {
    if (!Double.isFinite(seconds) || seconds <= 0.0) {
      throw new IllegalArgumentException("disconnectTimeout must be finite and positive");
    }
    return seconds;
  }

  private void resetAllArrays() {
    bootReferenceSeconds = Double.NaN;
    totalTransitions = 0L;
    for (int i = 0; i < cameraNames.length; i++) {
      states[i] = CameraState.AWAITING_FIRST_FRAME;
      lastFrameTimestampsSeconds[i] = Double.NaN;
      referenceTimestampsSeconds[i] = Double.NaN;
      disconnectCounts[i] = 0L;
      reconnectCounts[i] = 0L;
      acceptedEstimateCounts[i] = 0L;
      droppedEstimateCounts[i] = 0L;
    }
  }

  /**
   * Configures the disconnect timeout duration.
   *
   * @param disconnectTimeout Finite, positive timeout duration.
   * @return This tracker, for chaining.
   */
  public MultiCamFailoverTracker withDisconnectTimeout(Time disconnectTimeout) {
    this.disconnectTimeoutSeconds = validateTimeout(disconnectTimeout);
    return this;
  }

  /**
   * Configures the disconnect timeout duration in seconds.
   *
   * @param timeoutSeconds Finite, positive timeout in seconds.
   * @return This tracker, for chaining.
   */
  public MultiCamFailoverTracker withDisconnectTimeoutSeconds(double timeoutSeconds) {
    this.disconnectTimeoutSeconds = validateTimeoutSeconds(timeoutSeconds);
    return this;
  }

  /**
   * Registers an edge-triggered listener notified only when a camera changes {@link CameraState}.
   * Steady-state 50 Hz ticks with no state change never invoke this callback.
   *
   * @param listener Transition listener, or {@code null} to clear.
   * @return This tracker, for chaining.
   */
  public MultiCamFailoverTracker onStateTransition(Consumer<StateTransition> listener) {
    this.transitionListener = listener;
    return this;
  }

  /**
   * Resets all tracked timestamps, states, and counters back to initial boot state while keeping
   * camera registrations, timeout settings, and the transition listener intact.
   */
  public void reset() {
    resetAllArrays();
  }

  /**
   * Configured disconnect timeout in seconds.
   *
   * @return Timeout in seconds.
   */
  public double getDisconnectTimeoutSeconds() {
    return disconnectTimeoutSeconds;
  }

  /**
   * Configured disconnect timeout as a WPILib {@link Time}.
   *
   * @return Timeout measure.
   */
  public Time getDisconnectTimeout() {
    return Seconds.of(disconnectTimeoutSeconds);
  }

  /**
   * Number of registered cameras.
   *
   * @return Total camera count.
   */
  public int getCameraCount() {
    return cameraNames.length;
  }

  /**
   * Unmodifiable view of registered camera names in registration order.
   *
   * @return Registered camera names.
   */
  public List<String> getCameraNames() {
    return cameraNamesView;
  }

  /**
   * Looks up the zero-based index of a registered camera name without allocating.
   *
   * @param cameraName Camera name to find.
   * @return Zero-based index, or {@code -1} if not registered.
   */
  public int indexOfCamera(String cameraName) {
    if (cameraName == null) {
      return -1;
    }
    for (int i = 0; i < cameraNames.length; i++) {
      if (cameraNames[i].equals(cameraName)) {
        return i;
      }
    }
    return -1;
  }

  /**
   * Records a frame timestamp for a camera identified by name and updates its health against {@code
   * nowSeconds}.
   *
   * <p>Stale frames (older than {@code nowSeconds - disconnectTimeoutSeconds}), frames from the far
   * future ({@code > nowSeconds + 0.05 s}), non-finite timestamps, and out-of-order frames older
   * than the camera's latest recorded frame do not refresh liveness.
   *
   * @param cameraName Registered camera name.
   * @param frameTimestampSeconds Monotonic capture timestamp of the frame in seconds.
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @return {@code true} if the frame was fresh and accepted as a valid heartbeat, {@code false}
   *     otherwise.
   * @throws IllegalArgumentException if {@code cameraName} is not registered or {@code nowSeconds}
   *     is non-finite.
   */
  public boolean recordFrame(
      String cameraName, double frameTimestampSeconds, double nowSeconds) {
    int index = requireCameraIndex(cameraName);
    return recordFrame(index, frameTimestampSeconds, nowSeconds);
  }

  /**
   * Records a frame timestamp for a camera identified by zero-based index and updates its health
   * against {@code nowSeconds}.
   *
   * @param cameraIndex Zero-based camera index.
   * @param frameTimestampSeconds Monotonic capture timestamp of the frame in seconds.
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @return {@code true} if the frame was fresh and accepted as a valid heartbeat, {@code false}
   *     otherwise.
   * @throws IndexOutOfBoundsException if {@code cameraIndex} is out of range.
   * @throws IllegalArgumentException if {@code nowSeconds} is non-finite.
   */
  public boolean recordFrame(
      int cameraIndex, double frameTimestampSeconds, double nowSeconds) {
    checkCameraIndex(cameraIndex);
    requireFiniteNow(nowSeconds);
    ensureBootReference(nowSeconds);

    if (!Double.isFinite(frameTimestampSeconds)) {
      evaluateCamera(cameraIndex, nowSeconds);
      return false;
    }
    if (frameTimestampSeconds > nowSeconds + MAX_FUTURE_SKEW_SECONDS) {
      evaluateCamera(cameraIndex, nowSeconds);
      return false;
    }

    double previousFrameTs = lastFrameTimestampsSeconds[cameraIndex];
    if (!Double.isNaN(previousFrameTs) && frameTimestampSeconds < previousFrameTs) {
      // Out-of-order / duplicate older packet must not rewind the camera's freshness clock.
      evaluateCamera(cameraIndex, nowSeconds);
      return false;
    }

    double age = nowSeconds - frameTimestampSeconds;
    if (age > disconnectTimeoutSeconds) {
      // Frame is already stale on arrival; record its timestamp if newer, then evaluate timeout.
      lastFrameTimestampsSeconds[cameraIndex] = frameTimestampSeconds;
      referenceTimestampsSeconds[cameraIndex] = frameTimestampSeconds;
      evaluateCamera(cameraIndex, nowSeconds);
      return false;
    }

    lastFrameTimestampsSeconds[cameraIndex] = frameTimestampSeconds;
    referenceTimestampsSeconds[cameraIndex] = frameTimestampSeconds;
    transitionTo(cameraIndex, CameraState.ONLINE, nowSeconds);
    return true;
  }

  /**
   * Evaluates all registered cameras at {@code nowSeconds}, transitioning any camera whose latest
   * frame (or time since first evaluation if no frame ever arrived) has exceeded the disconnect
   * timeout to {@link CameraState#OFFLINE}.
   *
   * <p>Allocation-free in steady state; invokes {@link #onStateTransition(Consumer)} at most once
   * per camera whose state actually changed on this tick.
   *
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @return Number of state transitions that fired during this evaluation.
   * @throws IllegalArgumentException if {@code nowSeconds} is non-finite.
   */
  public int evaluate(double nowSeconds) {
    requireFiniteNow(nowSeconds);
    ensureBootReference(nowSeconds);
    int fired = 0;
    for (int i = 0; i < cameraNames.length; i++) {
      if (evaluateCamera(i, nowSeconds)) {
        fired++;
      }
    }
    return fired;
  }

  private void ensureBootReference(double nowSeconds) {
    if (Double.isNaN(bootReferenceSeconds)) {
      bootReferenceSeconds = nowSeconds;
    }
    for (int i = 0; i < cameraNames.length; i++) {
      if (Double.isNaN(referenceTimestampsSeconds[i])) {
        referenceTimestampsSeconds[i] = bootReferenceSeconds;
      }
    }
  }

  private boolean evaluateCamera(int index, double nowSeconds) {
    double ref = referenceTimestampsSeconds[index];
    double elapsed = nowSeconds - ref;
    if (elapsed > disconnectTimeoutSeconds && states[index] != CameraState.OFFLINE) {
      return transitionTo(index, CameraState.OFFLINE, nowSeconds);
    }
    return false;
  }

  private boolean transitionTo(int index, CameraState targetState, double nowSeconds) {
    CameraState previous = states[index];
    if (previous == targetState) {
      return false;
    }
    states[index] = targetState;
    totalTransitions++;
    if (targetState == CameraState.OFFLINE) {
      disconnectCounts[index]++;
    } else if (previous == CameraState.OFFLINE && targetState == CameraState.ONLINE) {
      reconnectCounts[index]++;
    }
    if (transitionListener != null) {
      transitionListener.accept(
          new StateTransition(
              index,
              cameraNames[index],
              previous,
              targetState,
              nowSeconds,
              lastFrameTimestampsSeconds[index]));
    }
    return true;
  }

  /**
   * Records an incoming {@link VisionPoseEstimate}'s timestamp against its camera, evaluates all
   * cameras at {@code nowSeconds}, and returns {@code true} if the estimate comes from a healthy
   * surviving camera and should be fused.
   *
   * <p>Unregistered cameras, null/non-finite estimates, or stale estimates from offline cameras are
   * rejected cleanly without interrupting surviving cameras.
   *
   * @param estimate Candidate vision pose estimate.
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @return {@code true} if the camera is {@link CameraState#ONLINE} and the estimate is fresh.
   */
  public boolean acceptEstimate(VisionPoseEstimate estimate, double nowSeconds) {
    Objects.requireNonNull(estimate, "estimate must not be null");
    requireFiniteNow(nowSeconds);
    ensureBootReference(nowSeconds);

    int index = indexOfCamera(estimate.cameraName());
    if (index < 0) {
      evaluate(nowSeconds);
      return false;
    }

    boolean freshPose = isFinitePose(estimate)
        && recordFrame(index, estimate.timestampSeconds(), nowSeconds);
    // Evaluate all sibling cameras so timeout transitions fire deterministically even when a dead
    // camera stops producing estimates altogether.
    for (int i = 0; i < cameraNames.length; i++) {
      if (i != index) {
        evaluateCamera(i, nowSeconds);
      }
    }

    if (freshPose && states[index] == CameraState.ONLINE) {
      acceptedEstimateCounts[index]++;
      return true;
    }
    droppedEstimateCounts[index]++;
    return false;
  }

  /**
   * Evaluates camera timeouts at {@code nowSeconds} and forwards every fresh estimate from
   * surviving cameras in {@code estimates} to {@code consumer}, skipping unregistered, non-finite,
   * or timed-out cameras without allocating intermediate collections.
   *
   * @param estimates Batch of candidate estimates (typically sorted oldest-first).
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @param consumer Sink receiving surviving estimates (for example, pose estimator fusion).
   * @return Count of estimates forwarded to {@code consumer}.
   */
  public int fuseSurviving(
      List<VisionPoseEstimate> estimates,
      double nowSeconds,
      Consumer<VisionPoseEstimate> consumer) {
    Objects.requireNonNull(estimates, "estimates must not be null");
    Objects.requireNonNull(consumer, "consumer must not be null");
    requireFiniteNow(nowSeconds);
    ensureBootReference(nowSeconds);

    int fusedCount = 0;
    for (int i = 0; i < estimates.size(); i++) {
      VisionPoseEstimate estimate = estimates.get(i);
      if (estimate == null) {
        continue;
      }
      int camIdx = indexOfCamera(estimate.cameraName());
      if (camIdx < 0) {
        continue;
      }
      if (isFinitePose(estimate)
          && recordFrame(camIdx, estimate.timestampSeconds(), nowSeconds)
          && states[camIdx] == CameraState.ONLINE) {
        acceptedEstimateCounts[camIdx]++;
        consumer.accept(estimate);
        fusedCount++;
      } else {
        droppedEstimateCounts[camIdx]++;
      }
    }

    // Evaluate all cameras (especially silent cameras that emitted 0 estimates in this batch).
    evaluate(nowSeconds);
    return fusedCount;
  }

  /**
   * Evaluates camera timeouts at {@code nowSeconds} and fuses every fresh estimate from surviving
   * cameras directly into a WPILib {@link PoseEstimator}.
   *
   * @param estimates Batch of candidate estimates (typically oldest-first).
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @param poseEstimator Target WPILib pose estimator.
   * @return Count of estimates added to {@code poseEstimator}.
   */
  public int fuseSurviving(
      List<VisionPoseEstimate> estimates,
      double nowSeconds,
      PoseEstimator<?> poseEstimator) {
    Objects.requireNonNull(poseEstimator, "poseEstimator must not be null");
    requireFiniteNow(nowSeconds);
    ensureBootReference(nowSeconds);
    Objects.requireNonNull(estimates, "estimates must not be null");

    int fusedCount = 0;
    for (int i = 0; i < estimates.size(); i++) {
      VisionPoseEstimate estimate = estimates.get(i);
      if (estimate == null) {
        continue;
      }
      int camIdx = indexOfCamera(estimate.cameraName());
      if (camIdx < 0) {
        continue;
      }
      if (isFinitePose(estimate)
          && hasValidStdDevs(estimate)
          && recordFrame(camIdx, estimate.timestampSeconds(), nowSeconds)
          && states[camIdx] == CameraState.ONLINE) {
        acceptedEstimateCounts[camIdx]++;
        poseEstimator.addVisionMeasurement(
            estimate.pose2d(), estimate.timestampSeconds(), estimate.stdDevs());
        fusedCount++;
      } else {
        droppedEstimateCounts[camIdx]++;
      }
    }

    evaluate(nowSeconds);
    return fusedCount;
  }

  private static boolean isFinitePose(VisionPoseEstimate estimate) {
    var pose = estimate.pose();
    if (pose == null || !Double.isFinite(estimate.timestampSeconds())) {
      return false;
    }
    var rot = pose.getRotation();
    return rot != null
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getZ())
        && Double.isFinite(rot.getX())
        && Double.isFinite(rot.getY())
        && Double.isFinite(rot.getZ());
  }

  private static boolean hasValidStdDevs(VisionPoseEstimate estimate) {
    var stdDevs = estimate.stdDevs();
    if (stdDevs == null) {
      return false;
    }
    return Double.isFinite(stdDevs.get(0, 0))
        && stdDevs.get(0, 0) > 0.0
        && Double.isFinite(stdDevs.get(1, 0))
        && stdDevs.get(1, 0) > 0.0
        && Double.isFinite(stdDevs.get(2, 0))
        && stdDevs.get(2, 0) > 0.0;
  }

  /**
   * Current health state of a camera by zero-based index.
   *
   * @param cameraIndex Zero-based camera index.
   * @return Current {@link CameraState}.
   */
  public CameraState getState(int cameraIndex) {
    checkCameraIndex(cameraIndex);
    return states[cameraIndex];
  }

  /**
   * Current health state of a camera by name.
   *
   * @param cameraName Registered camera name.
   * @return Current {@link CameraState}.
   */
  public CameraState getState(String cameraName) {
    return states[requireCameraIndex(cameraName)];
  }

  /**
   * Whether the camera at {@code cameraIndex} is currently {@link CameraState#ONLINE}.
   *
   * @param cameraIndex Zero-based camera index.
   * @return {@code true} if online.
   */
  public boolean isOnline(int cameraIndex) {
    checkCameraIndex(cameraIndex);
    return states[cameraIndex] == CameraState.ONLINE;
  }

  /**
   * Whether the named camera is currently {@link CameraState#ONLINE}.
   *
   * @param cameraName Registered camera name.
   * @return {@code true} if online.
   */
  public boolean isOnline(String cameraName) {
    return states[requireCameraIndex(cameraName)] == CameraState.ONLINE;
  }

  /**
   * Whether the camera at {@code cameraIndex} is currently {@link CameraState#OFFLINE}.
   *
   * @param cameraIndex Zero-based camera index.
   * @return {@code true} if offline.
   */
  public boolean isOffline(int cameraIndex) {
    checkCameraIndex(cameraIndex);
    return states[cameraIndex] == CameraState.OFFLINE;
  }

  /**
   * Whether the named camera is currently {@link CameraState#OFFLINE}.
   *
   * @param cameraName Registered camera name.
   * @return {@code true} if offline.
   */
  public boolean isOffline(String cameraName) {
    return states[requireCameraIndex(cameraName)] == CameraState.OFFLINE;
  }

  /**
   * Latest accepted frame timestamp for a camera in seconds, or {@link Double#NaN} if none seen.
   *
   * @param cameraIndex Zero-based camera index.
   * @return Latest frame timestamp in seconds, or {@link Double#NaN}.
   */
  public double getLastFrameTimestampSeconds(int cameraIndex) {
    checkCameraIndex(cameraIndex);
    return lastFrameTimestampsSeconds[cameraIndex];
  }

  /**
   * Latest accepted frame timestamp for a named camera in seconds, or {@link Double#NaN} if none
   * seen.
   *
   * @param cameraName Registered camera name.
   * @return Latest frame timestamp in seconds, or {@link Double#NaN}.
   */
  public double getLastFrameTimestampSeconds(String cameraName) {
    return lastFrameTimestampsSeconds[requireCameraIndex(cameraName)];
  }

  /**
   * Age of the camera's latest accepted frame at {@code nowSeconds}, or {@link Double#NaN} if no
   * frame has been recorded yet.
   *
   * @param cameraName Registered camera name.
   * @param nowSeconds Current monotonic robot timestamp in seconds.
   * @return Frame age in seconds ({@code nowSeconds - lastFrameTimestampSeconds}), or {@link
   *     Double#NaN}.
   */
  public double getFrameAgeSeconds(String cameraName, double nowSeconds) {
    int index = requireCameraIndex(cameraName);
    requireFiniteNow(nowSeconds);
    double last = lastFrameTimestampsSeconds[index];
    return Double.isNaN(last) ? Double.NaN : nowSeconds - last;
  }

  /**
   * Number of cameras currently in {@link CameraState#ONLINE}.
   *
   * @return Online camera count.
   */
  public int getOnlineCameraCount() {
    int count = 0;
    for (int i = 0; i < states.length; i++) {
      if (states[i] == CameraState.ONLINE) {
        count++;
      }
    }
    return count;
  }

  /**
   * Number of cameras currently in {@link CameraState#OFFLINE}.
   *
   * @return Offline camera count.
   */
  public int getOfflineCameraCount() {
    int count = 0;
    for (int i = 0; i < states.length; i++) {
      if (states[i] == CameraState.OFFLINE) {
        count++;
      }
    }
    return count;
  }

  /**
   * Whether at least one registered camera is currently {@link CameraState#ONLINE}.
   *
   * @return {@code true} if one or more cameras are online.
   */
  public boolean hasSurvivingCamera() {
    return getOnlineCameraCount() > 0;
  }

  /**
   * Whether the system is running in degraded failover mode (at least one camera {@link
   * CameraState#ONLINE} and at least one camera {@link CameraState#OFFLINE}).
   *
   * @return {@code true} if degraded but still localizing from surviving cameras.
   */
  public boolean isDegradedFailoverActive() {
    return getOnlineCameraCount() > 0 && getOfflineCameraCount() > 0;
  }

  /**
   * Number of times the named camera has transitioned to {@link CameraState#OFFLINE}.
   *
   * @param cameraName Registered camera name.
   * @return Disconnect transition count.
   */
  public long getDisconnectCount(String cameraName) {
    return disconnectCounts[requireCameraIndex(cameraName)];
  }

  /**
   * Number of times the named camera has recovered from {@link CameraState#OFFLINE} to {@link
   * CameraState#ONLINE}.
   *
   * @param cameraName Registered camera name.
   * @return Reconnect transition count.
   */
  public long getReconnectCount(String cameraName) {
    return reconnectCounts[requireCameraIndex(cameraName)];
  }

  /**
   * Number of pose estimates accepted for the named camera.
   *
   * @param cameraName Registered camera name.
   * @return Accepted pose estimate count.
   */
  public long getAcceptedEstimateCount(String cameraName) {
    return acceptedEstimateCounts[requireCameraIndex(cameraName)];
  }

  /**
   * Number of pose estimates dropped/gated out for the named camera.
   *
   * @param cameraName Registered camera name.
   * @return Dropped pose estimate count.
   */
  public long getDroppedEstimateCount(String cameraName) {
    return droppedEstimateCounts[requireCameraIndex(cameraName)];
  }

  /**
   * Total number of edge-triggered state transitions across all cameras since construction or the
   * last {@link #reset()}.
   *
   * @return Total transition count.
   */
  public long getTotalTransitionCount() {
    return totalTransitions;
  }

  private int requireCameraIndex(String cameraName) {
    Objects.requireNonNull(cameraName, "cameraName must not be null");
    int idx = indexOfCamera(cameraName);
    if (idx < 0) {
      throw new IllegalArgumentException("Unregistered camera: '" + cameraName + "'");
    }
    return idx;
  }

  private void checkCameraIndex(int cameraIndex) {
    if (cameraIndex < 0 || cameraIndex >= cameraNames.length) {
      throw new IndexOutOfBoundsException(
          "cameraIndex " + cameraIndex + " out of bounds for length " + cameraNames.length);
    }
  }

  private static void requireFiniteNow(double nowSeconds) {
    if (!Double.isFinite(nowSeconds)) {
      throw new IllegalArgumentException("nowSeconds must be finite");
    }
  }
}
