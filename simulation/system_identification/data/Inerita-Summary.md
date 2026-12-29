# Crazyflie Brushless system identification: E1, E2 and E3 data summary

This file covers the mass (E1), the geometry (E2) and the moments of inertia (E3) of our Crazyflie Brushless (CFB).
The experiments are described in `experiment_protocols.md` in the project repository (branch `sysid_estimation-adam`, folder `simulation/system_identification`).

## E1: mass

| Parameter | Value | Source |
| --- | --- | --- |
| **Total mass m**, as used in E3 | **40.88 g** | Given by the team |

Not recorded in the project files: the five separate weighings, the masses of the battery, decks and guards, the scale readings for the
centre of mass (R_f, R_l, a_x, a_y), and the resulting x_CoG and y_CoG. The uncertainty of m is therefore not known.

## E2: geometry

**The E2 parameters were not measured. They are taken straight from the Crazyflie Brushless (CFB) datasheet.**

| Parameter | Value | Source |
| --- | --- | --- |
| Motor-to-motor diagonal | 100 mm | Datasheet, as quoted in section E2 of the protocol |
| Arm length L_a | 50 mm | Half the diagonal |
| Lever arm ℓ | 35.4 mm | L_a / √2 |
| Side between neighbouring motors (s_x, s_y) | 70.7 mm | 2 ℓ |

Not recorded in the project files: the propeller radius R_p and the Flow deck position (x_flow, y_flow, z_flow).

## E3: moments of inertia

Ten gyro recordings made on 29 December 2026 with the bifilar pendulum.
All inertias are about the drone's centre of gravity, in kg·m².

### Result

| Axis | Mean inertia | Uncertainty (approx.) | Status |
| --- | --- | --- | --- |
| **Ixx** | **2.88 × 10⁻⁵** | ± 0.07 × 10⁻⁵ | Measured |
| **Iyy** | **2.98 × 10⁻⁵** | ± 0.05 × 10⁻⁵ | Measured |
| **Izz** | **4.9 × 10⁻⁵** | ± 0.4 × 10⁻⁵ | **ESTIMATE ONLY: mixed swings, see note 1** |

The uncertainties assume the thread lengths below are right (see note 2).

### Inputs

| Quantity | Ixx | Iyy | Izz |
| --- | --- | --- | --- |
| Mass m | 40.88 g | 40.88 g | 40.88 g |
| Thread spacing d | 69.4 mm | 69.4 mm | 69.4 mm |
| Thread length L | 430 mm | 430 mm | 330 mm |

The team gave all of these values. The thread lengths are still to be confirmed (see note 2).

Formula (E3.2), with g = 9.81 m/s²:

    I = m g d² T² / (16 π² L)

### Each recording

"Period T" is the value used for the inertia. "Peak rate" is the fastest rotation about the measured axis; E3's limit is 45 deg/s.

| Recording | Axis | Period T | Inertia | Peak rate |
| --- | --- | --- | --- | --- |
| `Inerita-xx-Measurement-1.csv` | x | 1.002 s | 2.86 × 10⁻⁵ | 97 deg/s |
| `Inerita-xx-Measurement-2.csv` | x | 1.007 s | 2.88 × 10⁻⁵ | 215 deg/s |
| `Inerita-xx-Measurement-3.csv` | x | 1.009 s | 2.90 × 10⁻⁵ | 364 deg/s |
| **Mean Ixx** | | **1.006 s** | **2.88 × 10⁻⁵** | |
| `Inerita-yy-Measurement-1.csv` | y | 1.024 s | 2.98 × 10⁻⁵ | 154 deg/s |
| `Inerita-yy-Measurement-2.csv` | y | 1.023 s | 2.98 × 10⁻⁵ | 8 deg/s (part used), 144 deg/s later |
| `Inerita-yy-Measurement-3.csv` | y | 1.023 s | 2.98 × 10⁻⁵ | 105 deg/s |
| **Mean Iyy** | | **1.023 s** | **2.98 × 10⁻⁵** | |
| `Inerita-zz-Measurement-1.csv` | z | 1.14 s (estimate) | 4.8 × 10⁻⁵ (estimate) | 61 deg/s |
| `Inerita-zz-Measurement-2.csv` | z | 1.16 s (estimate) | 5.0 × 10⁻⁵ (estimate) | 277 deg/s |
| `Inerita-zz-Measurement-3.csv` | z | 1.16 s (estimate) | 5.0 × 10⁻⁵ (estimate) | 245 deg/s |
| `Inerita-zz-Measurement-4.csv` | z | 1.15 s (estimate) | 4.9 × 10⁻⁵ (estimate) | 102 deg/s |
| **Mean Izz** | | **1.15 s (estimate)** | **4.9 × 10⁻⁵ (estimate)** | |

For Ixx and Iyy, T is the period for small swings. Large swings take slightly longer, so T was corrected to zero swing size.
`Inerita-yy-Measurement-2` needed no correction, because it starts with 12 s of gentle swing.
Without the correction, the means would be Ixx = 2.91 × 10⁻⁵ and Iyy = 2.99 × 10⁻⁵.

### Notes

1. **Izz is an estimate, not an E3-quality result.** All four z recordings contain the same three mixed oscillations, at about 1.05 to 1.06, 1.13 to 1.14 and 1.22 to 1.25 s.
   The twist and the sideways sway most likely feed into each other, and E3 says to reject such recordings.
   The pure twist period was estimated with a simplified sway model that uses the x gyro. It lies between about 1.10 and 1.19 s.
   `Inerita-zz-Measurement-4` holds only the z axis, so its estimate borrows the x-gyro information from the first three.
   The four values share the same model and setup, so their close agreement does not show accuracy.
   Measurement 4 was made with the threads still at 69.4 mm. Its L is taken as 330 mm, because its oscillations match the other three.
   A final Izz needs a recording with the threads about 50 mm apart and a gentle twist.
2. **Thread length for Ixx and Iyy is not fully confirmed.** The sideways sway suggests about 436 mm from the bar to the middle of the drone, which would leave about 400 mm of free thread.
   If L was really 400 mm, Ixx would be 3.09 × 10⁻⁵ and Iyy 3.20 × 10⁻⁵.
   For Izz, L must be measured from the bar to the knot where each thread splits, which is also not confirmed yet. If 330 mm runs past the knot, Izz is higher: 5.4 × 10⁻⁵ for L = 300 mm.
3. **Not done yet:** the steel rod check, and five releases per axis (three were made for x and y, four for z). The height of the centre of gravity needs a side photo and the results of E1 and E2.
4. **Plausibility:** Izz is the largest and is smaller than Ixx + Iyy = 5.86 × 10⁻⁵, as it must be.
   Published values for this drone (section 2.4 of the protocol) are 1.8 to 3.3 (Ixx), 2.4 to 3.6 (Iyy) and 3.0 to 5.9 (Izz), all × 10⁻⁵.
