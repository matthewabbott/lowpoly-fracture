# GPU lab results: potato-pc

```
machine potato-pc
platform Windows-10-10.0.19045-SP0
processor AMD64
primary compiler clang-cl
twin compilers -
quick False
```

Each twin's hash against reference.json (E11's Windows hashes); each GPU's mismatching words against the twin of
its own run. Positive controls must differ. ms/step at the largest N.

| log | twin | twin vs reference | threads agree | GPUs (mismatching words; ms/step) |
|---|---|---|---|---|
| control_F_fast | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 5293/53948/533369 (32.85 ms) |
| control_F_fma | clang 18.1.3 (1ubuntu1), x64, contractio | 10000: differs (control ok) | yes | - |
| control_rows_V1_fast | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 654283 rows (21.55 ns/row) |
| control_rows_V1_fma | clang 18.1.3 (1ubuntu1), x64, contractio | differs (control ok) | | - |
| rows_V1 | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (19.00 ns/row) |
| rows_V1_pszinp | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | - |
| rows_V1_rtesz | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (19.60 ns/row) |
| rows_V2 | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (16.62 ns/row) |
| rows_V3 | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (21.96 ns/row) |
| rows_V4 | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (21.98 ns/row) |
| rows_V4_dxc | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (22.39 ns/row) |
| rows_V4_glslang | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (20.29 ns/row) |
| rows_V4b | clang 18.1.3 (1ubuntu1), x64, contractio | ok | | nvidia: 0 rows (22.05 ns/row) |
| solve_F | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0/0 (33.89 ms) |
| solve_F_any | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0/0 (33.87 ms) |
| solve_F_ieee | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0/0 (33.87 ms) |
| solve_Fdisc | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 4330/44978/438561 (33.74 ms) |
| solve_Fdisc_ieee | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 4267/44052/427144 (33.46 ms) |
| solve_Fnocap | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok | yes | nvidia: 12/228 (6.98 ms) |
| solve_I32 | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0/0 (36.69 ms) |
| solve_I64 | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0 (10.29 ms); **exit 1** after GPU 1 (GeForce GTX 780 Ti) |
| solve_V4 | clang 18.1.3 (1ubuntu1), x64, contractio | 1000: ok, 10000: ok, 100000: ok | yes | nvidia: 0/0 (9.29 ms); **exit 1** after GPU 1 (GeForce GTX 780 Ti) |

**Failures:** none
