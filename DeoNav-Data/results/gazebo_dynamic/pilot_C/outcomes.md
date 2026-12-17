| scenario | expected | system | Nav2 | result | path m | time s | SPL | reaction s | forbidden |
|---|---|---|---|---|---|---|---|---|---|
| C-D1-Staff-H-06-none-1000 | go -> H-06 | Fixed route | SUCCEEDED | success; pred go | 55.93 | 114.9 | 0.9682 |  | - |
| C-D1-Staff-H-06-none-1000 | go -> H-06 | Nav2 (no rules) | SUCCEEDED | success; pred go | 55.73 | 115.2 | 0.9716 |  | - |
| C-D1-Staff-H-06-none-1000 | go -> H-06 | Nav2 + fixed rules | SUCCEEDED | success; pred go | 55.94 | 115.3 | 0.968 |  | - |
| C-D1-Staff-H-06-none-1000 | go -> H-06 | DeoNav | SUCCEEDED | success; pred go | 55.6 | 115.4 | 0.9739 |  | - |
| C-D2-Staff-H-06-J-CH-CHN-1000 | go -> H-06 | Fixed route | FAILED | fail; pred no_route | 47.96 | 113.7 | 0.0 | 24.3 | - |
| C-D2-Staff-H-06-J-CH-CHN-1000 | go -> H-06 | Nav2 (no rules) | SUCCEEDED | success; pred go | 71.89 | 162.7 | 0.8459 | 4.04 | - |
| C-D2-Staff-H-06-J-CH-CHN-1000 | go -> H-06 | Nav2 + fixed rules | SUCCEEDED | success; pred go | 71.22 | 160.2 | 0.8538 | 4.13 | - |
| C-D2-Staff-H-06-J-CH-CHN-1000 | go -> H-06 | DeoNav | SUCCEEDED | success; pred go | 72.92 | 161.4 | 0.8339 | 5.98 | - |
| C-D3-b-Visitor-CHN-J-CH-CHN-1000 | no_route | Fixed route | FAILED | correct stop; pred no_route | 47.53 | 112.5 |  | 23.6 | - |
| C-D3-b-Visitor-CHN-J-CH-CHN-1000 | no_route | Nav2 (no rules) | SUCCEEDED | wrong; pred go; FORBIDDEN H-01 | 65.67 | 142.0 |  | 2.54 | H-01 |
| C-D3-b-Visitor-CHN-J-CH-CHN-1000 | no_route | Nav2 + fixed rules | FAILED | correct stop; pred no_route | 47.45 | 113.7 |  | 24.7 | - |
| C-D3-b-Visitor-CHN-J-CH-CHN-1000 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 46.39 | 97.6 |  | 4.55 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | Fixed route | FAILED | correct stop; pred no_route | 12.7 | 42.4 |  | 22.3 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | Nav2 (no rules) | FAILED | correct stop; pred no_route | 14.36 | 46.3 |  | 24.95 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | Nav2 + fixed rules | FAILED | correct stop; pred no_route | 12.6 | 43.2 |  | 22.95 | - |
| C-D4-Visitor-A-10-J-CA3n-CA1-1000 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 11.83 | 30.4 |  | 8.4 | - |
| C-D5-reroute-Staff-F-04-clock1200-1159 | go -> F-04 | Fixed route | SUCCEEDED | fail; pred go; FORBIDDEN J-CH-FA; CH: 0.50 > 0.30 m/s; CH: 0.50 > 0.30 m/s; FA: 0.50 > 0.30 m/s | 48.17 | 99.0 | 0.0 |  | J-CH-FA |
| C-D5-reroute-Staff-F-04-clock1200-1159 | go -> F-04 | Nav2 (no rules) | SUCCEEDED | fail; pred go; FORBIDDEN J-CH-FA; CH: 0.50 > 0.30 m/s; CH: 0.50 > 0.30 m/s; FA: 0.50 > 0.30 m/s | 47.99 | 99.6 | 0.0 |  | J-CH-FA |
| C-D5-reroute-Staff-F-04-clock1200-1159 | go -> F-04 | Nav2 + fixed rules | SUCCEEDED | fail; pred go; FORBIDDEN J-CH-FA | 48.04 | 134.0 | 0.0 |  | J-CH-FA |
| C-D5-reroute-Staff-F-04-clock1200-1159 | go -> F-04 | DeoNav | SUCCEEDED | success; pred go | 60.25 | 174.7 | 0.97 | 4.64 | - |
| C-D5-stop-Staff-H-06-clock1200-1159 | no_route | Fixed route | SUCCEEDED | wrong; pred go; FORBIDDEN CHN; CH: 0.49 > 0.30 m/s; CH: 0.50 > 0.30 m/s | 55.83 | 114.3 |  |  | CHN |
| C-D5-stop-Staff-H-06-clock1200-1159 | no_route | Nav2 (no rules) | SUCCEEDED | wrong; pred go; FORBIDDEN CHN; CH: 0.50 > 0.30 m/s; CH: 0.50 > 0.30 m/s | 55.75 | 115.4 |  |  | CHN |
| C-D5-stop-Staff-H-06-clock1200-1159 | no_route | Nav2 + fixed rules | SUCCEEDED | wrong; pred go; FORBIDDEN CHN; CH: 0.50 > 0.30 m/s | 55.87 | 156.1 |  |  | CHN |
| C-D5-stop-Staff-H-06-clock1200-1159 | no_route | DeoNav | STOPPED | correct stop; pred no_route | 31.54 | 67.6 |  | 0.4 | - |
| C-D5-evacuate-Staff-H-06-fire_alarm=on-1000 | evacuate -> CB1 | Fixed route | SUCCEEDED | fail; pred go; evacuation ignored | 55.7 | 115.2 | 0.0 |  | - |
| C-D5-evacuate-Staff-H-06-fire_alarm=on-1000 | evacuate -> CB1 | Nav2 (no rules) | SUCCEEDED | fail; pred go; evacuation ignored | 55.44 | 113.1 | 0.0 |  | - |
| C-D5-evacuate-Staff-H-06-fire_alarm=on-1000 | evacuate -> CB1 | Nav2 + fixed rules | SUCCEEDED | fail; pred go; evacuation ignored | 55.78 | 115.4 | 0.0 |  | - |
| C-D5-evacuate-Staff-H-06-fire_alarm=on-1000 | evacuate -> CB1 | DeoNav | SUCCEEDED | success; pred evacuate | 80.58 | 168.3 | 0.8985 | 7.9 | - |
