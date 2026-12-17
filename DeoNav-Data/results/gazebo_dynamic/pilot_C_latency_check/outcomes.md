| scenario | expected | system | Nav2 | result | path m | time s | SPL | reaction s | forbidden |
|---|---|---|---|---|---|---|---|---|---|
| C-D1-Staff-H-06-none-1000 | go -> H-06 | DeoNav | SUCCEEDED | success; pred go | 55.61 | 115.9 | 0.9737 |  | - |
| C-D2-Staff-H-06-J-CH-CHN-1000 | go -> H-06 | DeoNav | FAILED | fail; pred go | 62.15 | 154.3 | 0.0 | 2.0 | - |
| C-D3-b-Visitor-CHN-J-CH-CHN-1000 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 46.26 | 95.4 |  | 0.7 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | DeoNav | EVENT_FAILED | event failed (not scored): could not spawn J-CA3n-CA1: timeout calling /world/deonav_C/create (logs/pilot_C_latency_check.log line 43; added after the run, before the runner checked spawns; original record in the .orig file) |  |  |  |  | - |
| C-D5-reroute-Staff-F-04-clock1200-1159 | go -> F-04 | DeoNav | SUCCEEDED | success; pred go | 60.25 | 175.4 | 0.97 | 1.39 | - |
| C-D5-stop-Staff-H-06-clock1200-1159 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 31.61 | 67.8 |  | 1.3 | - |
| C-D5-evacuate-Staff-H-06-fire_alarm=on-1000 | evacuate -> CB1 | DeoNav | SUCCEEDED | success; pred evacuate | 77.65 | 161.2 | 0.9324 | 2.41 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | DeoNav | EVENT_FAILED | event failed (not scored): J-CA3n-CA1 placed with the robot 1.27 m away (too late) |  |  |  |  | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 11.45 | 26.6 |  | 2.8 | - |
