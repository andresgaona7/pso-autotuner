# pso-autotuner

An automatic tuner that searches for controller gains by trying them on the
machine and scoring the sensor feedback, using particle swarm optimization
(PSO). The example tunes the synchronization controller of a two-motor H-type
gantry, the job the tuner originally did on real hardware.

The search itself is the easy part. Most of this code exists to make the
score **trustworthy on noisy hardware** and to **keep the machine away from
gains that only fail after a while**.

Portfolio write-up: [Letting a Swarm Tune the Machine](TODO-add-post-03-url)
<!-- TODO: replace with the live URL of the post_03 page before publishing -->

## What the code shows

```
 PSO proposes (kp, kd) ──► run the move N times on the gantry
        ▲                         │ each trial: encoder 1 − encoder 2
        │                         ▼
        │                 tripped, or peaks growing exponentially? ──► score = +inf
        │                         │ no
        │                         ▼
        │                 trial score (time-weighted squared error)
        │                         │
        │                         ▼
        └──── average of trials inside a Kalman-tracked band (odd trials ignored)
```

| Piece | File | What it does |
| --- | --- | --- |
| Particle swarm | `src/pso.cpp` | PSO with Clerc–Kennedy constriction coefficients, velocity limits, bounds, a seedable RNG, and a full log of every particle. Accepts `+inf` costs. |
| Trial score | `src/safeguards.cpp` | Time-weighted squared error, Σ t·e²·dt, sampled every millisecond. Weighting later samples more heavily rewards gains that settle well. An earlier score, √Σ\|e\|, can be selected instead. |
| Rejecting odd trials | `src/safeguards.cpp` | Runs each candidate several times. A scalar Kalman filter keeps a running estimate of the typical result, and trials outside a band around it are ignored. |
| Catching slow instability | `src/safeguards.cpp` | Finds the peak between each pair of zero crossings of the error, fits `a·exp(b·t)` to the peaks, and rejects the candidate if the fit is good (R² ≥ 0.63) and clearly growing. This catches oscillations too slow to see in a 10-second test. |
| Tuner | `src/tuner.cpp` | Ties it together. The integral gain is held fixed (zero by default) and only kp and kd are searched, because the integral gain made the search unstable and slow. |
| Gantry interface | `include/pso_autotuner/gantry.hpp` | `IGantry`: "run this move with these gains and give me the encoder data". |
| Simulated gantry | `src/gantry.cpp` | Two rails with mismatched drive loops, friction and a coupling bridge; trial-to-trial variation; occasional mechanical bumps; encoder quantization; a correction delay; and a trip limit standing in for drive protection. |

## Build, run, test

Requires a C++17 compiler and CMake 3.16 or newer. GoogleTest is downloaded
at configure time.

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

Run the example (about 3 seconds):

```sh
./build/tune_gantry --frequency 3
```

```
  iteration 15  best score     245.88  kp  9.155  kd 20.000

320 candidates, 2733 trials. Rejected as unstable: 5, tripped: 47
Best gains: kp = 9.155, ki = 0.000, kd = 20.000

Average |sync error| over 10 runs (simulated, encoder counts)
  without sync control: mean  16.89  peak   50.0
  with tuned gains:     mean   1.98  peak   18.5
```

Options: `--frequency HZ`, `--score twse|sqrt`, `--particles N`,
`--iterations N`, `--trials N`, `--seed N`, `--out DIR`. The program writes
`pso_best.csv` (best gains per iteration), `pso_evaluations.csv` (every
candidate, with how many trials were accepted and why any were rejected) and
two encoder traces, with and without the tuned controller, for plotting.

**These numbers come from the simulator.** They show that the loop and its
safeguards work. They are not the measured results from the real gantry
described in the write-up, and the simulator is not fitted to that machine.

## Using it on a real machine

Implement `IGantry::run_trial`: set the synchronization gains on your motion
controller, run the move, record both encoders at a fixed rate, and fill in
`TrialData` (set `tripped` if the drive stopped). Then construct a
`GantryTuner` with it in place of `SimulatedGantry`. Choose the gain bounds
with care: every candidate the swarm proposes runs on the machine.

## What was removed or simulated

The original tuner talked to a vendor motion card through its proprietary
driver library, which can't be redistributed. That layer is replaced by the
`IGantry` interface and the simulated gantry. Recorded machine data and the
MATLAB/Simulink models used during development are not included.

## Changes from the original code

- The peak-fit instability check was prototyped in Python; it is ported to
  C++ here and also requires the fitted curve to grow (last-to-first peak
  ratio ≥ 1.5), so a steady or decaying oscillation that fits well is not
  rejected.
- The odd-trial filter now tests each trial against the band before updating
  it, lets only accepted trials move the band, and starts the band from the
  median of the first three trials. In the original, one outlier could drag
  the band away and cause the following normal trials to be rejected.
- The random number generator is a seeded `std::mt19937`, so runs are
  repeatable.
- The PSO is generic in the number of variables, and the hardware calls are
  behind an interface.

## License

MIT. See [LICENSE](LICENSE).
