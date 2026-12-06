# WIF3008 Real-Time Systems Group Project: Smart Parking Control

Wokwi ESP32-C3 (Arduino template) + FreeRTOS. Critical event: the last free bay is occupied,
and the entrance display must show FULL within **50 ms** (bay sensor event to display update).

## Files

| Path | What it is |
|---|---|
| `sketch.ino` | Firmware: 5 application tasks, link with FIFO / urgent-first policy, experiment controller, logging |
| `diagram.json` | Wokwi circuit: ESP32-C3, I2C LCD 16x2 (SDA 8, SCL 9), red lamp GPIO4, green lamp GPIO5, button GPIO6 |
| `libraries.txt` | Wokwi library list (`LiquidCrystal I2C`, used only for LCD init) |
| `logs/run_excerpt.log` | Lines from our final run used in the report (summaries, first 100 ms, all FULL messages, Part 3 first cycle) |
| `logs/full_run.log` | Full Serial Monitor output of the final run (copy it from Wokwi, see below) |
| `tools/parse_log.py` | Recomputes start delay, response time and deadline misses from raw log lines; draws figures |
| `tools/fig_prediction.py` | Draws the Part 1 predicted schedule |
| `docs/` | Architecture diagram source, figures, report |

## Run it (reproduce every number in the report)

1. Open the Wokwi project https://wokwi.com/projects/482681798786758657 (or create a new ESP32-C3 Arduino project and paste `sketch.ino`,
   `diagram.json` and `libraries.txt`).
2. Press Start. One boot runs four experiments back to back (about 25 s of simulated time):

| Phase | Workload | Changed parameter |
|---|---|---|
| `SCHED_NORMAL` | 10 s, cars every 250 ms, STATUS 100 ms, ANALYTICS 200 ms | spurious sensor events every **50 ms** |
| `SCHED_STRESS` | same | spurious sensor events every **3 ms** |
| `COMM_FIFO` | 10 cycles x 200 ms: R@0, R@2, U@4, R@50..54, U@56; tx 10 ms | link policy **FIFO** |
| `COMM_URGENT_FIRST` | same workload | link policy **urgent-first** |

3. Wait for `#RUN_END`, then copy the Serial Monitor text into `logs/full_run.log`.
4. `python3 tools/parse_log.py logs/full_run.log --out results --figs`
   (needs Python 3 + matplotlib). It prints per-task and per-class results and checks them
   against the board's own `SUM_` lines.

All inputs are scripted, so runs are deterministic: our two full runs produced byte-identical logs.
Simulation speed shown by Wokwi does not matter; all times are simulated board time.

After `#RUN_END` the board enters DEMO mode: press the blue button to simulate a car arriving
(or leaving when FULL). Each display change prints its end-to-end time.

## Log format (times in microseconds since the phase's t0)

```
JOB,phase,task,id,kind,release_us,start_us,finish_us,deadline_us,start_delay_us,response_us,met
MSG,phase,id,src,class,kind,free,ver,applied,event_us,tx_start_us,tx_end_us,rx_us,done_us,e2e_us,deadline_us,met
TRACE,phase,ANALYTICS_J0_CHUNK,i,t_us     (end of each 1 ms of work in analytics job 0, gaps = preemption)
```

Clock: `esp_timer_get_time()` (1 us). FreeRTOS tick is 1000 Hz but no measurement uses ticks.

## Submitted version

Commit: `<fill in after pushing>`
