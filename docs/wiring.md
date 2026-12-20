# Puck bot wiring map (Project 3 · Sonar Puck Patrol)

Sources:
- **Signal pins:** the pin map in `esp32_readIR.ino`, which the team marked as verified and the car runs on.
- **Physical layout and power:** the walk-around video of the car.

The video is only 720p, so it can't show which wire colour goes to which pin. Section 0 lists every point that still needs checking by eye or with a multimeter.

**37 connections in 6 groups:** Power (6), Motor-driver control (6), Motors (4), IR sensors (9), Front sonar (6), Right sonar (6).

---

## 0. Check these before unplugging anything

| # | Check | Why it matters |
|---|---|---|
| C1 | With the ESP32 on, measure the breadboard **+ rail** against the **− rail**. Is it 3.3 V or 5 V? | IR sensors on 5 V send 5 V into GPIO 13/34/35, which can damage the ESP32. HC-SR04s on 3.3 V *plus* the 1k/2k divider give only about 2.2 V on Echo, which is too low for the ESP32 to read. |
| C2 | Is anything plugged into the ESP32 **VIN** pin? | The video shows the micro-USB cable plugged in. Don't also feed VIN from the power bank, because two supplies on one board fight each other. |
| C3 | Find the wire that joins **L298N GND** to **ESP32 GND**, and tag it first. | Without a shared ground, the motor commands stop working. |
| C4 | Read the white labels printed next to the ESP32 pins (D23, D22 …) and compare them with the pin map in section 1. | The pin positions below assume the board orientation in the video: antenna on the left, USB on the right. |

---

## 1. ESP32 pin map (DOIT DevKit V1, 30 pins)

Board as in the video: chip facing up, **antenna on the left, USB on the right**. Positions count from the antenna end.

**Bottom row** (the busy one, plugged into the breadboard):

| Pos | Pin | Used for |
|---|---|---|
| 1 | EN | — |
| 2 | VP (36) | — |
| 3 | VN (39) | — |
| 4 | **G34** | IR right OUT |
| 5 | **G35** | IR centre OUT |
| 6 | **G32** | L298N ENB |
| 7 | **G33** | L298N IN4 |
| 8 | **G25** | L298N IN3 |
| 9 | **G26** | L298N IN2 |
| 10 | **G27** | L298N IN1 |
| 11 | **G14** | L298N ENA |
| 12 | G12 | — **leave empty** (boot pin: anything plugged in here can stop the board from booting or flashing) |
| 13 | **G13** | IR left OUT |
| 14 | GND | ground |
| 15 | VIN | — (see C2) |

**Top row:**

| Pos | Pin | Used for |
|---|---|---|
| 1 | **G23** | Right sonar Echo (through the divider) |
| 2 | **G22** | Right sonar Trig |
| 3–9 | TX0, RX0, G21, G19, G18, G5, G17 | — |
| 10 | **G16** | Front sonar Echo (through the divider) |
| 11 | **G4** | Front sonar Trig |
| 12 | G2 | on-board blue status LED (no wire) |
| 13 | G15 | — |
| 14 | GND | ground |
| 15 | **3V3** | 3.3 V out |

---

## 2. Every connection

Fill in the **Colour** column as you label each wire.

### Power
| ID | From | To | What it carries | Colour |
|---|---|---|---|---|
| P1 | Power bank USB port 1 | ESP32 micro-USB port | 5 V + GND for the ESP32 (USB cable, seen in video) | |
| P2 | Power bank USB port 2 (spliced/taped USB cable) | L298N **+12V (VS)** screw terminal | 5 V motor supply, red wire (**verify**) | |
| P3 | Same spliced cable | L298N **GND** screw terminal | Motor supply ground, black wire (**verify**) | |
| P4 | L298N **GND** screw terminal | ESP32 GND / breadboard − rail | Common ground (**must exist**, C3) | |
| P5 | ESP32 **3V3** pin | Breadboard **+** rail | Sensor supply (**verify voltage**, C1) | |
| P6 | ESP32 **GND** pin | Breadboard **−** rail | Sensor ground | |

### Motor-driver control (ESP32 → L298N)
On ENA and ENB, the small jumper caps must be **removed**: the wire goes on the pin that isn't the 5 V one.

| ID | ESP32 pin | L298N pin | Job | Colour |
|---|---|---|---|---|
| D1 | G14 | ENA | Left motor speed (PWM) | |
| D2 | G27 | IN1 | Left motor direction | |
| D3 | G26 | IN2 | Left motor direction | |
| D4 | G25 | IN3 | Right motor direction | |
| D5 | G33 | IN4 | Right motor direction | |
| D6 | G32 | ENB | Right motor speed (PWM) | |

### Motors (L298N → TT gear motors)
**Mark the two wires of each motor before unscrewing.** If a pair goes back the other way round, that wheel runs backwards and the PID turns the wrong way.

| ID | L298N | Motor | Colour |
|---|---|---|---|
| M1 | OUT1 | Left motor, wire A | |
| M2 | OUT2 | Left motor, wire B | |
| M3 | OUT3 | Right motor, wire A | |
| M4 | OUT4 | Right motor, wire B | |

### IR line sensors (HW-201, 3 pins each: VCC, GND, OUT)
Left and right are as seen from behind the car, looking forward.

| ID | Sensor pin | To | Colour |
|---|---|---|---|
| I1 | Left VCC | + rail | |
| I2 | Left GND | − rail | |
| I3 | Left OUT | **G13** | |
| I4 | Centre VCC | + rail | |
| I5 | Centre GND | − rail | |
| I6 | Centre OUT | **G35** | |
| I7 | Right VCC | + rail | |
| I8 | Right GND | − rail | |
| I9 | Right OUT | **G34** | |

### Front sonar (HC-SR04: VCC, Trig, Echo, GND)
| ID | From | To | Colour |
|---|---|---|---|
| F1 | VCC | + rail (**verify 3.3 V or 5 V**) | |
| F2 | GND | − rail | |
| F3 | Trig | **G4** | |
| F4 | Echo | 1 kΩ resistor, end A | |
| F5 | 1 kΩ end B (the divider's middle point) | **G16** *and* 2 kΩ end A | |
| F6 | 2 kΩ end B | − rail | |

### Right sonar (HC-SR04)
| ID | From | To | Colour |
|---|---|---|---|
| R1 | VCC | + rail (**verify**) | |
| R2 | GND | − rail | |
| R3 | Trig | **G22** | |
| R4 | Echo | 1 kΩ resistor, end A | |
| R5 | 1 kΩ end B (the divider's middle point) | **G23** *and* 2 kΩ end A | |
| R6 | 2 kΩ end B | − rail | |

How the divider works: `Echo ──1k──●──2k── GND`, and the point marked ● goes to the ESP32 pin. 5 V × 2/3 ≈ 3.3 V.

---

## 3. Safe re-wiring procedure

1. **Take photos first.** Photograph every module from two angles. These photos are your undo button.
2. **Remove power.** Unplug both cables from the power bank and take the bank off the car.
3. **Label before you unplug.** Wrap a masking-tape flag near *both* ends of each wire with its ID from this page, for example `D2 G27→IN1`, and write the wire's colour in the table.
4. **Work one group at a time:** unplug → re-route → re-plug → tick it off → next group. Never have two groups loose at once.
5. **Order:** IR sensors → front sonar → right sonar → L298N control → motors → power last.
6. **After each group,** give every wire a light tug and compare with your photo.
7. **Do a multimeter beep test before powering up:**
   - every GND point beeps to the − rail
   - **+ rail to − rail must NOT beep** (if it does, there's a short)
   - each GPIO wire beeps to its module pin

## 4. First power-up after re-wiring

1. **Lift the car so the wheels are off the floor.** Power the ESP32 from the laptop USB only, with the motor supply unplugged.
2. **IR check:** move tape under each sensor. Its red LED should switch, and the log's `IR:` field should read `100` for left, `010` for centre and `001` for right.
3. **Motor check:** plug in the motor supply with the wheels still lifted. Both wheels should spin **forward**. With the tape under the left sensor, the left wheel should slow and the right speed up. If a wheel runs backwards, its M-pair is swapped.
4. **Sonar check:** the current sketch has sonar turned off, so use the beep test from step 7 above for now, then check properly with `TestSensors` later.

## 5. Cable-management bundles

| Bundle | Wires | Route |
|---|---|---|
| A · Front harness | I1–I9, F1–F6 | Along the centre line to the front. Tape it every ~5 cm. |
| B · Right sonar | R1–R6 | Along the right edge. Keep the divider resistors on the breadboard next to the ESP32. |
| C · Control ribbon | D1–D6 | These come from neighbouring pins (bottom row, positions 6–11). Keep them as a flat ribbon in the same order. |
| D · Motor power | P2, P3, M1–M4 | Lower deck only, away from the Echo wires: motor noise causes false sonar readings. |

- Use the shortest jumper that still leaves about 1 cm of slack. No loops bigger than about 3 cm.
- Leave slack where the bamboo hook and arms move.
- Keep G12 empty.
