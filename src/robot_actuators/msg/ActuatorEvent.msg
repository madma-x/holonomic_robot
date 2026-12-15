# One entry of the action engine's timeline, on /actuators/events.
builtin_interfaces/Time stamp
uint32 job_id         # 0 = engine-level event
string action
string kind           # job_queued | job_started | step_started | step_done | step_failed |
                      # event | cleanup | job_done | engine
string step
string actuator
float32 target_deg    # NaN when not applicable
float32 reached_deg
float32 current_ma
float32 duration_s
string message
