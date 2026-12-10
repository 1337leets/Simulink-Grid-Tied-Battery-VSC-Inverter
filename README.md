# Grid-Tied Battery VSC Inverter | Simulink

A step-by-step Simulink / Simscape Electrical model of a **10 kW grid-tied battery energy storage system (BESS)**, built for teaching: every step adds one idea to the previous model, and every step comes with a script that runs it and prints what it shows.

![Step 3b model](images/step03b_model.png)

## Project

- 10 kW, 400 V / 50 Hz grid, two-level IGBT inverter switching at 5 kHz
- Battery directly on the DC link (224 LFP cells in series, 28 Ah, ~20 kWh, 717–750 V between 10 and 90 % SOC); from step 4a a 150-cell, 42 Ah pack (~20 kWh, ~495 V) behind a DC-DC converter, with the DC link held at 750 V
- Grid-following control: SRF-PLL and dq current control at Tc = 200 µs
- An EMS sends P* and Q* (P > 0 discharges into the grid, P < 0 charges); the inverter delivers them within its current limit (1.1 pu) and the SOC limits of the BMS (10–90 %)

## Steps

| Step | Folder / model | What it adds | Main result |
|---|---|---|---|
| 1 | `01_open_loop/vsi_01_open_loop` | Switching bridge, L filter, grid; references computed from a phasor model | 9.96 kW for 10 kW requested, but nothing corrects drift |
| 2a | `02_current_control/vsi_02a_avg_pll` | Averaged inverter, SRF-PLL | PLL locks; a 10° phase jump settles in 31 ms |
| 2b | `02_current_control/vsi_02b_current_ctrl` | dq PI current control, decoupling, current limit, voltage limit, anti-windup | P and Q follow the EMS; anti-windup cuts the peak current after saturation from 37 A to 22 A |
| 2c | `02_current_control/vsi_02c_switching` | Same controller on the switching bridge: carrier PWM, oversampled (period-average) measurements | Same P/Q as the averaged model; THD 4.3 % |
| 3a | `03_battery/vsi_03a_battery` | Battery (Table-Based) + DC-link capacitor, BMS SOC, SOC limits, one day of EMS operation (time-compressed) | SOC held within 10–90 %; Q delivered with a full or empty battery; 96.8 % efficiency at 10 kW |
| 3b | `03_battery/vsi_03b_lcl` | LCL filter, damping, grid- vs inverter-side current feedback (Variant Source), Q compensation | THD 4.3 % → 1.0 % |
| 4a | `04_dc_link/vsi_04a_dcdc` | Battery behind a bidirectional DC-DC converter (half bridge); battery current loop; the inverter holds Vdc with an energy loop and battery power feedforward | Vdc within 16 V of 750 V for 8 kW / −5 kW steps (109 V without feedforward) |
| 4b | `04_dc_link/vsi_04b_pv` | 5 kWp PV string with a boost converter: MPPT (perturb and observe with trend removal), PV voltage and current loops; the battery balances the PV | A cloud (1000 → 300 W/m²) moves the grid power by 0.2 kW instead of 3.9 kW; MPPT ≥ 99.7 % |
| 4c | `04_dc_link/vsi_04c_wind` | 5 kW wind turbine (PMSG, diode rectifier, boost): optimal-torque MPPT (P&O on the speed for comparison); the battery balances PV and wind | λ held at 7.9 (Cp ≥ 98 % of max) through 10 → 12 → 8 m/s; grid power moves by 0.2 kW |

Each folder holds, per step:

| File | Purpose |
|---|---|
| `build_XX_*.m` | Builds the model from scratch (later steps copy blocks from or Save-As the previous model) |
| `params_XX_*.m` | All parameters, with the reasoning behind them; loaded by the model's `PostLoadFcn` / `InitFcn` |
| `run_XX_*.m` | Runs the test, prints a results table and plots the figure |
| `vsi_XX_*.slx` | The built model |

To try a step, open MATLAB in its folder and run its `run_` script; the model can also be opened and simulated directly.

## dq current control design

The controller of step 2b is reused unchanged in every later step. It runs once per PWM carrier period (Tc = 200 µs) and has four parts: an SRF-PLL that gives the grid angle, a Park transform of the measured currents, the dq current controller, and a modulator that rotates the voltage reference back to abc.

![Controller, top level](images/step02b_controller.png)

### Plant

Seen from the inverter terminals, the L filter (Lf = 5 mH, Rf = 0.5 Ω) in the dq frame of the PLL is

```
v_inv,d = v_pcc,d + Rf·i_d + Lf·di_d/dt − ω·Lf·i_q
v_inv,q = v_pcc,q + Rf·i_q + Lf·di_q/dt + ω·Lf·i_d
```

The PCC voltage acts as a disturbance and the ω·Lf terms couple the two axes.

### Control law

```
v_d* = PI(i_d* − i_d) + v_pcc,d − ω·Lf·i_q
v_q* = PI(i_q* − i_q) + v_pcc,q + ω·Lf·i_d
```

The measured PCC voltage is fed forward and the cross terms are cancelled (decoupling), so each axis reduces to the same first-order plant 1/(Lf·s + Rf) with its own PI controller.

![dq current controller](images/step02b_current_controller.png)

### Current reference

With the PLL locked, v_q = 0 and v_d is the PCC phase peak voltage (amplitude-invariant Park transform), so

```
i_d* =  2·P* / (3·v_d)
i_q* = −2·Q* / (3·v_d)
```

The reference vector is limited to |i_dq| ≤ 1.1 pu = 22.4 A peak. The d axis has priority: active power is served first and the remaining current is available for reactive power.

### PI tuning

The PI zero is placed on the plant pole (pole-zero cancellation):

```
Kp = Lf·ωc = 9.4 V/A        Ki = Rf·ωc = 942 V/(A·s)        fc = 300 Hz
```

The open loop then becomes ωc/s, and the closed loop is first order with bandwidth fc. What limits fc is the loop delay: sampling, one period of computation and the zero-order hold of the PWM reference add about Td = 1.5·Tc = 300 µs. The phase margin is

```
PM = 90° − ωc·Td·180/π = 90° − 32° ≈ 58°
```

Doubling fc to 600 Hz would leave only about 25°. In the switching model (step 2c) the period-average measurement adds half a period, so Td = 2·Tc and the margin at 300 Hz is about 47°.

The modulator compensates the same delay in angle: the inverse Park transform uses θ + k_delay·Tc·ω (k_delay = 1.5 in the averaged model, 2 in the switching model), so the applied voltage is not 5 to 7° behind the reference at 50 Hz.

### Voltage limit and anti-windup

With linear sinusoidal PWM the inverter can produce at most |v_dq| ≤ Vdc/2. When the demand exceeds this, v_q is kept and v_d is cut. v_d is mostly the grid-voltage feedforward, while v_q (≈ ω·Lf·i_d) is small, so cutting v_d lets the d current loop give way (P drops) while the q loop keeps control of Q. Cutting v_q first was tried and P collapsed to −1 kW.

While the limit is active, the integrators are pulled back to the voltage that was actually applied (back-calculation through the tracking input of the PID block). The integrator input is then Ki·e + Kt·(v_applied − Kp·e − I). With Kt = Ki/Kp (= Rf/Lf = 100 s⁻¹) the error terms cancel:

    dI/dt = (Ki/Kp)·(v_applied − I)

so the integrator follows the applied voltage, whatever the current error. In the step 2b test this cuts the peak current after saturation from 37 A to 22 A.

A faster tracking gain looks tempting but is worse. With Kt = ωc the integrator is driven to v_applied − Kp·e. That value is right only while the error is large. Once the current catches up, the offset stays in the integrator and decays with the slow plant mode Rf/Lf (10 ms) that the pole-zero cancellation leaves in the disturbance response. In the averaged model, a 10 kW step that hits the voltage limit then reaches 90 % in 22 ms instead of 7 ms, with 10 A of error still left 10 ms after a DC-link sag (0.1 A with Kt = Ki/Kp).

### PLL

The SRF-PLL drives the normalised v_q to zero with a PI controller. Linearised, it is a second-order loop:

```
Kp = 2·ζ·ωn        Ki = ωn²        fn = 20 Hz, ζ = 0.707
```

Its frequency correction is limited to ±5 Hz. After a +10° grid phase jump it settles in 31 ms.

The PLL is about 15 times slower than the current loop, so the two loops barely interact. A faster PLL would follow the PCC voltage distortion more closely and couple with the current loop on a weak grid.

## Results

### Step 2b: current control

P*/Q* steps, a +10° grid phase jump, a request above the current limit and a DC-link sag below what the inverter needs, with and without anti-windup.

| Event | P [kW] | Q [kvar] |
|---|---|---|
| P* = 10 kW | 9.99 | +0.01 |
| Q* = −4 kvar | 10.01 | −3.98 |
| After the phase jump | 10.00 | −4.02 |
| P* = 15 kW (current limit) | 11.07 | +0.03 |
| Vdc = 645 V (voltage limit) | 8.02 | −3.98 |

![Step 2b results](images/step02b_results.png)

### Step 2c: switching model

The stage 2b controller drives the IGBT bridge unchanged (only the delay compensation goes from 1.5 to 2 Tc).

- A single sample on the carrier peak always falls in the zero vector and reads ~5/6 of the PCC voltage (278 V instead of 329 V); the current reference 2P*/(3v_d) comes out too large and P = 10.6 kW. Averaging the samples over one carrier period (oversampling ADC) fixes it: 10.01 kW.
- A first-order RC anti-aliasing filter, sampled only on the carrier peaks, left a 3.6 % second harmonic in the current.
- Current THD at 10 kW: 4.3 % (low order 0.7 %, switching band 4.3 %).

![Step 2c results](images/step02c_results.png)

### Step 3a: battery, one day of operation

06:00–24:00, compressed to 0.9 s (1 h = 50 ms, battery capacity scaled by the same factor). The EMS charges 4 kW around midday and discharges 10 kW in the evening. Both requests exceed the usable energy on purpose.

| Hour | Situation | P* EMS | P* after SOC limits | P | Q | SOC |
|---|---|---|---|---|---|---|
| 10:00 | charging | −4.00 | −4.00 | −4.00 | 0.00 | 50.8 % |
| 13:30 | full, Q* = −3 kvar | −4.00 | −0.03 | −0.03 | −2.99 | 90.0 % |
| 18:45 | discharging | 10.00 | 10.00 | 10.01 | −0.01 | 47.9 % |
| 21:00 | empty, Q* = +4 kvar | 10.00 | −0.05 | −0.04 | +3.99 | 9.9 % |

- Reactive power needs no stored energy: Q* is delivered with a full or an empty battery.
- Below 10 % / above 90 % SOC the BMS curves force a small charge / discharge, otherwise the inverter losses and the Q exchange keep draining an empty battery.
- Time compression has a side effect: the battery voltage falls 72000× faster than in reality, so the DC-link capacitor releases C·dV/dt (~200 W). The run script separates it from the energy balance.

![Step 3a results](images/step03a_results.png)

### Step 3b: LCL filter

L1 = 3 mH, Cf = 10 µF (star), L2 = 2 mH; with the grid inductance the resonance is at 1.3 kHz. L1 + L2 equals the former L filter, so the current controller is unchanged.

| Case | P / Q at 10 kW | Q at Q* = −4 kvar | THD |
|---|---|---|---|
| L filter (step 3a) | 10.00 / 0.00 | −4.00 | 4.3 % |
| Grid-side current feedback, no damping | 9.99 / +0.01 | −4.00 | 1.1 % |
| Grid-side current feedback, Rd = 4.1 Ω (default) | 10.00 / +0.01 | −4.00 | 1.0 % |
| Inverter-side current feedback, no damping | unstable (330 A) | — | — |
| Inverter-side feedback, Rd, no Q compensation | 10.01 / +0.52 | −3.50 | 1.0 % |
| Inverter-side feedback, Rd, Q compensation | 10.02 / +0.01 | −4.00 | 1.0 % |

- With a loop delay of 2 Tc the critical frequency is 1/(8 Tc) = 625 Hz. The resonance lies above it, so grid-side current feedback is stable even without damping, and inverter-side feedback is not. Below the critical frequency it would be the other way round.
- The damping resistor costs 27 W (0.27 %).
- With inverter-side feedback the filter capacitor adds its reactive power (~0.5 kvar) at the PCC; lowering Q* by that amount compensates it. Grid-side feedback needs no compensation.

![Step 3b results](images/step03b_results.png)

### Step 4a: DC-DC converter and DC-link voltage control

The battery no longer sets the DC-link voltage. A 150-cell pack (~495 V) feeds the link through a bidirectional half bridge with L_b = 5 mH; the link is held at Vdc* = 750 V, so the duty cycle is about V_bat/Vdc = 0.66. The control is split between the two converters:

- **DC-DC: battery current.** i_bat* = P_bat*/V_bat, with P_bat* from the EMS and SOC limits. A PI with Kp = L_b·ωc and Ki = Kp·ωc/10 (fc = 300 Hz) sets the inductor voltage; the duty is d = (V_bat − v_L)/Vdc. Same Tc, delay and carrier as the inverter.
- **Inverter: DC-link voltage.** The loop works on the stored energy W = C·Vdc²/2, which is linear in power (dW/dt = P_in − P_out). A PI on W − W* (Kp = ωv, Ki = ωv²/3, fv = 20 Hz, ~72° phase margin) gives the inverter P*; Q* still comes from the EMS.
- **Feedforward.** The measured battery power V_bat·i_bat is added to the inverter P*, so the PI only has to correct losses and transients. Without it, a power step ΔP moves Vdc by roughly ΔP/(C·Vdc·ωv).

DC-DC control: the measurements are averaged over one carrier period and sampled at Tc, then reach the battery current loop through local tags. The duty passes the same compute delay and carrier comparison as the inverter.

![Step 4a DC-DC control](images/step04a_dcdc_control.png)

Vdc control, inside the inverter controller: energy loop on top, battery power feedforward in the middle, Q* from the EMS at the bottom.

![Step 4a Vdc control](images/step04a_vdc_control.png)

Test: P_bat* = 8 kW at 0.05 s, Q* = −4 kvar at 0.15 s, P_bat* = −5 kW at 0.22 s, Vdc* 750 → 720 V at 0.32 s.

| Case | P_bat* 0 → 8 kW: peak ΔVdc / settling | 8 → −5 kW: peak ΔVdc / settling | Vdc* → 720 V: settling |
|---|---|---|---|
| A: feedforward on | +13.2 V / 5.7 ms | −16.3 V / 2.8 ms | 8.8 ms |
| B: feedforward off | +58.3 V / 54 ms | −108.9 V / 59 ms | 9.2 ms |

Settling: Vdc (averaged over one carrier period) stays within ±1 % of its reference.

| Case A | P_bat | P_grid | Q | Efficiency | I_bat |
|---|---|---|---|---|---|
| Discharge, Q* = −4 kvar | 8.00 kW | 7.65 kW | −3.99 kvar | 95.6 % | 16.3 A |
| Charge | −5.00 kW | −5.22 kW | −4.00 kvar | 95.8 % | −10.1 A |

- Battery current ripple: 6.9 A peak to peak (design 6.7 A).
- With feedforward on, what remains is the time the inverter current needs to follow: an 8 kW step hits its voltage limit for a few ms (see the anti-windup section). With the earlier tracking gain Kt = ωc the same test gave +20.9 V and 57 ms.
- At the charge step the grid power briefly swings to about −17 kW while the inverter current reverses; it is over within ~1 ms.
- The test stays below 8 kW because the inverter's current limit (10 kVA) also has to carry the losses and Q. When the inverter saturates, the Vdc loop loses control of the link.

![Step 4a model](images/step04a_model.png)

![Step 4a results](images/step04a_results.png)

### Step 4b: PV string with boost converter and MPPT

A 5 kWp PV string (720 cells: Voc = 490 V, MPP 413 V / 12.2 A / 5.03 kW at 1000 W/m²) joins the step 4a DC link through a second half bridge (L_pv = 5 mH, C_pv = 470 µF). Battery converter, PV converter and DC-link capacitor now sit in one subsystem, "DC link: battery + PV".

![Step 4b DC link](images/step04b_dc_link.png)

- **PV control:** MPPT → PV voltage loop → PV current loop → duty. The current loop and the duty d = (V_pv − v_L)/Vdc are the same as for the battery. The voltage loop sets i_pv* from V_pv − V_pv* (Kp = C_pv·ωv, fv = 50 Hz, PI zero at ωv/4).
- **PV voltage loop gain:** the linearised plant is 1/(C_pv·s + G), with the string conductance G = −dI/dV = 0.03 S at the MPP but 0.47 S near Voc. Kp should not be much smaller than G. With C_pv = 100 µF (Kp = 0.03 A/V), V_pv still lagged its reference by 40 V after 0.1 s at start-up.
- **MPPT, perturb and observe:** ±4 V every 10 ms. Two corrections were needed:
  - *Capacitor energy.* The converter measures the inductor current, so V·i_L also contains the energy C_pv gives up when V_pv steps down: about 75 W for 4 V in 10 ms, far more than the true power change near the MPP. Uncorrected, P&O kept stepping down (413 → 350 V). The MPPT adds C_pv/2·(V_end² − V_start²)/T back to get the string power.
  - *Irradiance trend (dP-P&O).* While the irradiance rises, every step looks like a gain and plain P&O walks away from the MPP: after the cloud V_pv fell to 365 V and the MPPT reached only 89.7 %. The string power is now measured in two windows at the end of each period (after V_pv has settled). Their difference is the irradiance trend, which is scaled to a whole period and subtracted before the step is judged.
- **EMS:** P* is now the grid power. The DC-DC converter takes P_bat* = P* − P_pv, so the battery absorbs or covers the PV changes. That alone left the converter losses to the grid (P_grid ≈ 2.9 kW for P* = 3 kW). A slow integrator on P* − P_grid (P_grid measured by the inverter control, crossover ~3 Hz, limit ±0.5 kW) adds them to the battery share.
- **Vdc control:** as in step 4a; its feedforward is now the battery power plus the PV power.

PV control: MPPT → PV voltage loop → PV current loop → duty → carrier PWM.

![Step 4b PV control](images/step04b_pv_control.png)

DC-DC control: the "Battery share" block computes P_bat* = P* − P_pv plus the loss correction. The PV measurements are also passed on to the Vdc control (dc_meas).

![Step 4b DC-DC control](images/step04b_dcdc_control.png)

Vdc control: the feedforward is V_bat·I_bat + V_pv·I_pv.

![Step 4b Vdc control](images/step04b_vdc_control.png)

Test: P* = 3 kW from 0.05 s; a cloud takes the irradiance from 1000 to 300 W/m² (0.20 to 0.22 s) and back (0.34 to 0.38 s). The ramps are time compressed: a real cloud edge takes seconds. Case B keeps P_bat* = P* (`bal_on = 0`).

| Case | Window | P_mpp | P_pv | MPPT | P_bat | P_grid |
|---|---|---|---|---|---|---|
| A: battery balances | 1000 W/m² | 5.03 kW | 5.01 kW | 99.7 % | −1.89 kW | 3.01 kW |
| | 300 W/m² | 1.39 kW | 1.38 kW | 99.8 % | +1.78 kW | 3.00 kW |
| | 1000 W/m² again | 5.03 kW | 5.02 kW | 99.9 % | −1.84 kW | 3.00 kW |
| B: battery fixed | 1000 W/m² | 5.03 kW | 5.03 kW | 99.9 % | 3.00 kW | 7.73 kW |
| | 300 W/m² | 1.39 kW | 1.39 kW | 100.0 % | 3.00 kW | 4.30 kW |
| | 1000 W/m² again | 5.03 kW | 4.99 kW | 99.2 % | 3.00 kW | 7.65 kW |

- **During the cloud:** the grid power moves by 0.18 kW in case A and by 3.94 kW in case B. Vdc stays within ±0.6 V of 750 V in case A and ±1.5 V in case B.
- **Before the correction:** P_grid in case A was 2.90 to 2.92 kW, and the MPPT reached 98.2 % after the cloud. The loss integrator first ran at the 1 µs solver step instead of Tc, because a MATLAB Function block inherits the fastest input rate; it then swung between its ±0.5 kW limits. The block is now fixed to Tc.
- **Ripple:** the PV current ripple is 7.4 A peak to peak (design 7.4 A) and the V_pv ripple 0.4 V.

![Step 4b model](images/step04b_model.png)

![Step 4b results](images/step04b_results.png)

### Step 4c: small wind turbine (PMSG, diode rectifier, boost)

A 5 kW wind turbine joins the step 4b DC link: rotor R = 1.75 m (5.1 kW at 12 m/s, Cp_max = 0.50 at λ = 8), a 10 pole-pair PMSG (ψ = 0.49 Wb, Ls = 5 mH), a diode rectifier (V_w ≈ 390 V at 5 kW) and a third half bridge as a boost (L_w = 5 mH, C_w = 470 µF). The rotor inertia is time compressed (J = 0.11 kg m² instead of ~2 kg m²), like the irradiance ramps of step 4b.

![Step 4c DC link](images/step04c_dc_link.png)

- **Wind control:** MPPT → boost current loop → duty → carrier PWM. Current loop and duty are the same as for the battery and the PV.
- **MPPT, optimal torque (default):** at λ_opt the turbine power is k_opt·ω³ with k_opt = ρ/2·π·R⁵·Cp_max/λ_opt³, so the boost draws P_w* = k_opt·ω³. A rotor that is too fast is braked harder than the wind drives it, and the other way round, so the speed settles at λ_opt. Only the rotor speed is measured; the Cp curve must be known.
- **MPPT, P&O (comparison):** P&O on the power command (as for the PV) stalled the turbine: below λ_opt a fixed power command is unstable (the rotor slows, the turbine power falls, the rotor slows further). The P&O now steps the speed reference (±1.5 rad/s every 20 ms) and a speed PI (15 Hz) sets the generator torque. It needs no turbine data, but it climbs slowly.
- **Model notes:** the shaft has one inertia (turbine and generator lumped in the PMSG block); two rigidly coupled inertias gave dependent states and the start-up solve dropped the capacitor voltages. The PMSG zero sequence is excluded (floating star point); with it the partitioning solver failed at t = 0.
- **EMS:** P_bat* = P* − P_pv − P_wind plus the loss correction. **Vdc control:** the feedforward is battery + PV + wind power.

Wind control: MPPT → current loop → duty → PWM.

![Step 4c wind control](images/step04c_wind_control.png)

DC-DC control: the battery share also subtracts the wind power (w_meas).

![Step 4c DC-DC control](images/step04c_dcdc_control.png)

Vdc control: the feedforward is V_bat·I_bat + V_pv·I_pv + V_w·I_w.

![Step 4c Vdc control](images/step04c_vdc_control.png)

Test: PV at 1000 W/m², P* = 3 kW from 0.05 s; the wind goes from 10 to 12 m/s (0.15 to 0.20 s) and from 12 to 8 m/s (0.35 to 0.37 s).

| Case | Wind | ω | λ | Cp/Cp_max | P_avail | P_wind | P_bat | P_grid |
|---|---|---|---|---|---|---|---|---|
| A: optimal torque | 10 m/s | 45.4 rad/s | 7.95 | 99.4 % | 2.95 kW | 2.89 kW | −4.87 kW | 2.99 kW |
| | 12 m/s | 53.9 rad/s | 7.86 | 98.4 % | 5.10 kW | 4.85 kW | −6.73 kW | 3.00 kW |
| | 8 m/s | 36.3 rad/s | 7.94 | 99.3 % | 1.51 kW | 1.48 kW | −3.39 kW | 3.00 kW |
| B: P&O (speed) | 10 m/s | 45.1 rad/s | 7.89 | 98.7 % | 2.95 kW | 2.73 kW | −4.59 kW | 3.00 kW |
| | 12 m/s | 56.5 rad/s | 8.24 | 98.5 % | 5.10 kW | 5.22 kW | −7.13 kW | 2.99 kW |
| | 8 m/s | 43.5 rad/s | 9.52 | 90.8 % | 1.51 kW | 1.44 kW | −3.35 kW | 3.01 kW |

P_avail is the turbine power at Cp_max; P_wind is the electrical power into the boost (after the generator losses). PV gives 5.0 kW throughout.

- **Optimal torque** follows λ_opt through both gusts; λ leaves 8 only while the rotor speeds up or slows down. **P&O** gets there too at 10 and 12 m/s, but after the drop to 8 m/s it is still climbing down at 0.6 s (λ = 9.5). Its power is also rougher, because each step moves the rotor energy. While the rotor speeds up, P&O windows can read higher than P_avail (5.22 kW at 12 m/s): the speed is not settled yet.
- **Grid and DC link:** the grid power moves by 0.20 kW (A) and 0.32 kW (B); Vdc stays within ±1 V of 750 V.
- **Ripple:** the boost current ripple is 7.5 A peak to peak, the V_w ripple 0.5 V.

![Step 4c model](images/step04c_model.png)

![Step 4c results](images/step04c_results.png)

## Modelling notes

- Fixed-step discrete solver, Ts = 1 µs for the switching models; the controller runs at Tc = 200 µs (one carrier period).
- Simscape networks use the partitioning local solver (about 20× faster than Backward Euler here); the LCL model needs `PartitionMethod = MERGE`.
- Simscape logging is off (`SimscapeLogType = none`); the signals of interest are logged with signal logging.

## Original open-loop models

`dc_fed_grid_connected_vsi_open_loop.slx` (Specialized Power Systems) and `dc_fed_grid_connected_vsi_open_loop_simscape2026.slx` (converted to Simscape Electrical) are the starting point of the project. Step 1 rebuilds the same circuit with native Simscape Electrical blocks.

![DC-fed grid-connected VSI (open loop)](images/dcopenvsi.png)

## Possible next steps

- Grid support: Q(V) and P(f) droop
- Grid-forming / islanded operation
- Dead time, SVPWM

## Tools

MATLAB and Simulink R2026a with Simscape and Simscape Electrical.
