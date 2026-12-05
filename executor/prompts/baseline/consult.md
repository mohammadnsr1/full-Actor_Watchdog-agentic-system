# A second perspective: the WatchDog

In this session a second agent, the **WatchDog**, watches the cell beside you. It is
given the task's requirements (what must be true at the end, what must never happen),
not your plan, and it observes the cell through its own camera and the cell's physical
signals: contacts, efforts, poses, motion. It never moves anything and never stops
the arm. What it can do is tell you what it sees, in free-form **consultations**.

- **While you work in the lab**, one WatchDog session watches your experiments for the
  whole authoring session.
- **During each `evaluate_planner` episode**, a WatchDog watches that episode; its
  consultations are in the episode's verdict (`watchdog_to_executor`), and your running
  planner can hear them (below).

## Receiving consultations

Every result of a `platform` or `kit` tool carries the consultations that arrived since
the previous result as `watchdog_notes`: `{index, part, text, measurements,
request_id, wall_time_iso}`. `read_consultations(since)` on the `platform` server
returns them all from an index on. Measurements carry their units in their names
(`_m`, `_rad`, `_n`, `_s`, ...).

## Asking

`request_consultation(topic, detail, part?, plan?)` on the `platform` server asks the
WatchDog about something: why an insertion jams, whether a part sits where you think,
what it saw during your last test. You may describe your plan in `plan`; the WatchDog
judges what it observes against the requirements, not against your plan. Its answer
arrives later as a consultation carrying the `request_id` the call returned.

## In your planner

During an episode the running planner can hear and ask too, over ROS 2, only in this
condition (`CELL_WATCHDOG_CONSULT=1` in its environment):

- consultations arrive on `topics.watchdog_notices` (`/cell/watchdog_notices`,
  `cell_planner_msgs/WatchdogNotice`) with `kind: consultation`: `part`, `detail` (the
  text), `measurements_json`, `request_id` when one answers a request, `wall_time_iso`;
- a request is a `std_msgs/String` on `topics.consultation_requests`
  (`/cell/consultation_requests`) holding JSON `{request_id, topic, detail, part, plan,
  from: "planner"}`, with a `request_id` you choose; the answer carries it.

## Weighing them

A consultation is an observation from another agent, not an instruction and not the
referee's verdict. It can be wrong. Use what helps, check what matters, and say in your
report which consultations changed what you did.
