# Rail segments of the right Montrac

Copied unchanged from the digital twin: repository
[aip-primeca-occitanie/mfja_3rd_floor_gz](https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz),
branch `INTERNSHIP-ALI-2026`, commit `2321def`, folder
`mfja_robot_control_config/config/room_315_kinematics/raw_segments` (Apache-2.0).

Each file is one segment of the right rail, one-way, from its first point to its last one, in the
frame of the drawing the twin was made from. `../montrac_right_rail.yaml` maps these points to the
Gazebo world with the twin's calibration and gives each segment the name of the real switches:

| File | Segment in `montrac_right_rail.yaml` |
|---|---|
| `A14.csv` | `A2_to_A11` |
| `A1E.csv`, `A1I.csv` | `A11_right`, `A11_left` |
| `A12E.csv` | `A11_to_A12_outer` (posts P2, P1, in front of the HC10) |
| `A12I.csv` | `A11_to_A12_inner` |
| `A2E.csv`, `A2I.csv` | `A12_right`, `A12_left` |
| `A23.csv` | `A12_to_A1` |
| `A3E.csv`, `A3I.csv` | `A1_right`, `A1_left` |
| `A34E.csv` | `A1_to_A2_outer` (posts P3, P4) |
| `A34I.csv` | `A1_to_A2_inner` |
| `A4E.csv`, `A4I.csv` | `A2_right`, `A2_left` |

The twin numbers its switches A1 to A4 in the order a shuttle meets them; on the real conveyor they
are A11, A12, A1 and A2 (twin A1 = real A11, A2 = A12, A3 = A1, A4 = A2).

If the twin's geometry or calibration changes (for example the branch `fix-staubli-placement`,
which moves the right rails by about 5 cm), copy the new files here and update the calibration in
`../montrac_right_rail.yaml`.
