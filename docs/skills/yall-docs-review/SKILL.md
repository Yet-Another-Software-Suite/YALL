---
name: yall-docs-review
description: Review or write the YALL docs (the GitBook pages under docs/) so a new FRC programmer can learn YALL from them. Use when adding, editing or reviewing any page under docs/, when restructuring a SUMMARY.md, or when someone says the docs are hard to learn from. Checks the learning path, page type, length, examples and YALL house style, and reports where a beginner gets stuck.
---

# YALL docs review

The docs live in this repository under `docs/`, one folder per GitBook space: `docs/home`, `docs/documentation` (tutorials, how-to guides, tuning, concepts) and `docs/api-reference`. `docs/gitbook-docs.yaml` lists the spaces. `docs/javadocs` is generated; never review or edit it by hand.

The docs exist so that a student who has never used YALL can add a camera, see AprilTags, correct the robot's position with them, and run it on a robot. Accuracy matters, but a page that is accurate and still leaves the reader stuck has failed. Review every page as that student.

## The reader

Assume the reader:

* Knows basic Java (classes, fields, methods). The YALL camera API is Java only.
* Has used WPILib a little, including a drivetrain, but may not know pose estimators or odometry beyond the names.
* Does not know AprilTags, camera calibration, standard deviations, field of view or coordinate frames.
* Has one camera (PhotonVision, Limelight or Synapse), or a QuestNav headset, or none yet, and has never used YALL.
* Is often reading on a phone at a build meeting, with a camera that is not mounted yet.
* Is a high school student with a short attention span. They skim, and give up at the first wall of text.

If a page needs more than this, it says so at the top and links to where to learn it (WPILib docs for pose estimators and coordinate systems, the camera vendor's docs for its own setup).

## Step 1: Place the page in the learning path

Read `docs/documentation/SUMMARY.md` first (or the `SUMMARY.md` of the space the page is in). Decide which type the page is, and check that it sits in the matching section:

| Type | Answers | Belongs in | Must not contain |
| --- | --- | --- | --- |
| Tutorial | "Teach me, start to finish" | Tutorials | Options the reader does not need yet, tables of every method |
| How-to | "How do I do X on my robot?" | How-To Guides, or Tuning for camera and filter tuning | Background theory beyond a sentence or two, with a link for more |
| Concept | "Why does it work this way?" | Understanding | Step-by-step instructions, full option lists |
| Reference | "What does this option do?" | API Reference (`docs/api-reference`, one page per class) | Tutorials, opinions, long stories |

Flag any page that mixes two types.

## Step 2: Walk the page as the reader

Go through the page top to bottom and ask at each section:

1. **Do I know every word here yet?** Flag terms used before they are explained or linked: `VisionCamera`, `VisionSystem`, pose estimate, robot-to-camera transform, field of view, ambiguity, standard deviations, MegaTag2, pipeline, pose filter, verbosity.
2. **Can I tell what I should see now?** Every tutorial step ends with something the reader can check: it builds, a tag or target shows on the dashboard, the robot's pose moves on a Field widget. A step that only adds code with nothing to check is a stuck point.
3. **What do I do if it did not work?** Each tutorial step names the one or two most likely failures and how to fix them (wrong camera name, robot-to-camera transform measured from the wrong point or with the wrong sign, `update()` not called every loop, the camera's vendordep missing, wrong field layout).
4. **Where do I go next?** GitBook already shows Previous and Next buttons at the end of every page, in table of contents order, so tutorial pages must not add a "Next" section that links the following step. Flag one if you find it. Only the last page of a tutorial, or a page whose next step is somewhere other than the following page in the table of contents, should point the reader on, under a heading that says what it is, such as "Read more" or the step's name.

## Step 3: Check the whole path, not just the page

When reviewing a tutorial or the table of contents, check the reader can get through this whole sequence without leaving the tutorials:

1. Install YALL and the vendordep for the reader's camera.
2. Understand the pieces in a sentence each: the camera (`VisionCamera` and its config), the pose filter, the vision system, and the simulated world.
3. See a tag in simulation, as early as possible.
4. Correct the robot's position: feed accepted estimates into the drivetrain's pose estimator with `addVisionMeasurement`, and watch it on a Field widget.
5. Run it on the real robot: camera name, measured mounting position, calibration, checking the estimate against a known spot on the field.
6. Tune it: standard deviations and the pose filter, with the numbers to try and what the graph should look like.
7. Fix it when it misbehaves: a troubleshooting page for the common failures.

Any missing step is the most important finding in the review.

## Step 4: Size and repetition

* A tutorial step should be readable in one sitting: aim for under about 1,200 words in one tab.
* A concept page explains one idea. Over about 2,500 words, it is probably several pages.
* A reference page can be long, but every option gets a heading, a one line summary first, then the detail.
* When two pages repeat the same steps for different vendors (PhotonVision, Limelight, Synapse), use tabs for the vendor-specific lines and keep the shared steps once.
* Flag two pages that explain the same confusion in different ways (for example choosing a pose estimation mode and tuning the pose filter). Merge them, or give each a clear different job.

### Easy to scan

Every page, reference pages included, should be quick to read on a phone:

* **Short sentences.** Aim for under about 25 words. Split any sentence over about 35 words.
* **Short paragraphs.** Split a paragraph over about 70 words, or turn it into bullets or numbered steps. One idea per bullet.
* **Lists, not long sentences.** Three or more items, options or cases in one sentence become a bulleted list.
* **Plain words.** Write "use", not "utilize", "start from", not "seed", and "isn't", not "is not". Explain a term the first time it appears.
* **Tables only for short cells,** such as numbers, names, units and ✅ / ⚠️ comparison grids. A table with a sentence in any cell scrolls sideways on a phone: make it a list, with the first column in bold (`**name**: what it does`). When a table becomes a list, update text that points at it ("the table below", "each row", "the Download column").
* **Keep every fact and link** when shortening. Split and reword, don't cut content.

A wall of text or a wide prose table on a tutorial or how-to page is **Major**: the reader stops there.

### Steps: steppers first, sub-step pages for complex work

Anything the reader does in order, such as setup steps, a tuning sequence or checks on the robot, goes in a GitBook stepper on the page, not in numbered headings:

```markdown
{% stepper %}
{% step %}
### Mount the camera

What to do, then **Check it:** what the reader should see.
{% endstep %}

{% step %}
### Measure the standard deviations

...
{% endstep %}
{% endstepper %}
```

* **Prefer one page with a stepper.** If the steps fit in one sitting (the sizes above), keep them on one page. A how-to with three to eight steps belongs on one page.
* **Split into sub-step pages only for complex work:** when a single step needs its own code tabs and a complete file, or the steps together are far too long for one page. Each sub-step page sits under its overview page in `SUMMARY.md`. Each sub-step page still puts its own parts in a stepper.
* **Step headings have no numbers.** The stepper numbers the steps, so `### Mount the camera`, not `### 1. Mount the camera`. Inside a step, a further heading goes one level down (`####`).
* **Each step ends with something to check,** as Step 2 asks.
* **Tabs can go inside a step, but tabs cannot go inside tabs.** For a stepper inside a tab (one per framework, or per tool), flatten any code-language tabs in its steps into a short list or separate code blocks.
* **Keep what is not a step outside the stepper:** "Before you start", "The complete file", "Check it", "What you should see" and "If it did not work".
* **Point at a step by its name, not its number,** such as "as in [Measure the standard deviations](#measure-the-standard-deviations)": the numbers move when a step is added.

Flag numbered headings (`## 1. ...`) for ordered steps as **Minor**. Flag a short sequence spread across several pages, or a long one crammed into a single stepper, as **Major**.

### Splitting a long page into subpages

When a concept page runs long or mixes types (a concept with a setup walkthrough, troubleshooting or a complete example), split it:

* **Turn the page into a folder.** Move `page.md` to `page/README.md` with `git mv`. GitBook serves a folder's README at the old URL, so links and bookmarks keep working. Relative links and image paths in the moved text gain one `../`.
* **The overview keeps the concept:** how it works, creating and using it, its options. It ends with a "More on ..." table listing each subpage and what it covers.
* **Each subpage covers one job,** such as "Tune the pose filter for a turret camera" or "Troubleshooting QuestNav", and opens with a sentence saying what it covers and linking back to the overview.
* **Nothing says "above" or "below" about text on another page.** Link to it by name instead.
* **Update every link into a moved section,** across the documentation and API reference spaces, and in other repos' docs that link here (YAMS's and YAGSL's `docs/`). Keep a short section with the old heading where other pages link to it, pointing to the new place, so the old anchor still lands somewhere.
* **Renaming a page changes its URL.** `.gitbook.yaml` redirects are ignored by this repo's site setup, so add the redirect in GitBook's site settings, and say so in the PR.
* **Parallel variants go in tabs, not headings:** one tab per camera vendor (PhotonVision, Limelight, Synapse, QuestNav) rather than four "For Limelight" headings. Check nothing links to the headings first.

## Step 5: Examples

* Every code block compiles as shown, or says clearly that it is a fragment and where it goes.
* Every tutorial has a complete file at the end, with imports.
* Commands v2, Commands v3 and other framework tabs (such as Kitbot or YAMS SwerveDrive) agree, apart from the documented differences.
* Where a step differs by camera vendor, it names the class to use for each of PhotonVision, Limelight and Synapse, so a reader can follow along with any camera.
* Never show C++ or Python for the camera API; only the old Limelight-only library has them.
* Placeholder standard deviations and camera positions are called out as placeholders, with how to measure the real ones.
* A complete file has its imports. Check every call in it exists in the current API (the Javadoc's search index lists every method).
* Every code fence closes on a line of its own. Text after a closing ` ``` ` leaves the block open, and the rest of the page renders as code. Each page has an even number of fence lines.

## Step 6: YALL house style

These apply to every page:

* No em dashes. Use a comma, colon, parentheses or a new sentence.
* YALL is "Yet Another Localization Library". It supports several camera vendors, so never describe it as a Limelight library.
* Example robot code uses the `first.robot` package with `first/Main.java`, never `frc.robot`.
* Say SystemCore, never RIO or roboRIO.
* Describe how the current code works, plainly. Never write "needs a release newer than X" or "in releases greater than X". Mention a gap until the next release in the PR, not on the page.
* Past changelog entries are a record of each release: fix their formatting, but don't rewrite them.
* Name every camera vendor a step applies to; when a feature only works with one vendor, say so at the top of the section.
* Robot-to-camera positions are given forward, left, up, then roll, pitch, yaw, measured from the robot's center on the floor, with units on every number.
* Java signatures take WPILib `Measure` types, never `double` for physical quantities.
* Images have alt text that describes what the reader should notice.
* Link text names the destination ("Simulating cameras"), never "here".
* Never tell the reader to press Enter on a dashboard: that disables the robot. Values are applied by clicking away from the field.
* **Link every function and class.** In `docs/documentation`, every YALL function or class named in inline code links to the section of its page in the API reference that lists it, such as ``[`withDisconnectAlerts(...)`](https://yall.yassrobotics.com/api-reference/java-reference/yall/vision-system#methods)``. In `docs/api-reference`, every YALL class and function links to the hosted Javadoc (`https://yet-another-software-suite.github.io/YALL/javadocs/`), at the method's anchor, such as `yall/VisionSystem.html#withDisconnectAlerts(boolean)`. Leave user code (`Robot.robotPeriodic()`), WPILib methods and vendor library methods (PhotonLib, LimelightLib, SynapseLib, QuestNavLib) as plain code. A class not in the hosted Javadoc yet (such as one still in an open PR) stays plain until it is released.
* **Link the right class.** A method name several classes share (`update`, `close`, `getCamera`, `withStdDevs`, `setPipelineIndex`) links to the class the sentence is about. A method the reader writes themselves is not linked.
* **A class with no API reference page gets one** before it is linked, in the format of its neighbours (an "In short" line, the declaration, an example, constructors, methods tables, behavior, related pages), and is added to the API reference `SUMMARY.md`.
* **Never put a link inside a link.** Code such as `setRobotPose(Pose2d)` inside link text is fine; check a code span with square brackets, such as `Matrix<N3, N1>[]`, is wrapped once.
* **Anchors follow GitBook's ids,** not GitHub's: lowercase; `&` becomes `and`, and `<` and `>` become `less-than` and `greater-than`; spaces, `/`, `(` and `;` become hyphens; dots stay; every other punctuation mark (apostrophes, colons, commas, quotes, `)`, `?`, `+`) is dropped; runs of hyphens become one. A heading that starts with a digit gets `id-` in front. "Pose Estimation & Filtering" is `#pose-estimation-and-filtering`, "The robot program won't start" is `#the-robot-program-wont-start`, "Offset Offloading (External vs. Internal)" is `#offset-offloading-external-vs.-internal`, and "2. Confirm the gyro reads CCW+" is `#id-2.-confirm-the-gyro-reads-ccw`. A link or code in a heading does not change its id, and a `<summary>` title or a footnote (`#user-content-fn-1`) gets an id too. When unsure, read the ids from the live page.
* Links to another GitBook space use the absolute `https://yall.yassrobotics.com/...` URL. Links to the examples use their GitHub URL on `main`.
* Headings are not escaped: `\## Heading` renders as text.

## Step 7: Check it renders

GitBook adds a preview to each PR: `gh pr checks <number>` lists a "GitBook (./documentation)" and a "GitBook (./api-reference)" check whose link is the preview revision. Open every page the PR changes in the preview, not on the live site, and look for Markdown that rendered as text: `{% %}` tags, `](https://` link syntax, code fences, table rows, `**`, `#` headings and raw HTML. Check every relative link, image and anchor resolves, and that every link added to the API reference or the Javadoc lands on an anchor that exists. Then view each page at phone width: no table or text should scroll the page sideways.

Flag anything that renders wrong as a **Blocker**.

## Report

Report findings as a table, worst first:

| Severity | Page | Where | Stuck point | Fix |
| --- | --- | --- | --- | --- |

Severity:

* **Blocker:** the reader cannot continue (a missing step in the path, code that does not compile, a step with no way to check it worked).
* **Major:** the reader continues but is confused or learns the wrong thing (an unexplained term, a page in the wrong section, a mixed-type page).
* **Minor:** style, length or house-style issues.

End with the single change that would help the most readers, if only one gets made.

When asked to fix rather than review, make the Blocker and Major fixes, keep the page's existing tabs and structure, and follow the house style above.
