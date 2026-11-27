# Autonomous Motion Functions

All blocking autonomous motion functions are declared in [`include/motion.h`](../include/motion.h).

## Straight & Turn Motions

### `drive`
```cpp
bool drive(double distance_in, double speed_pct = 100.0, double timeout_s = 0.0);
```
Drives straight for a given distance.
- `distance_in`: Distance to drive in inches (positive = forward, negative = reverse).
- `speed_pct` *(optional)*: Max speed percentage (`0` to `100`, default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`0.0` = no timeout, default `0.0`).

**Example:**
```cpp
drive(24.0);
drive(15.0, 60.0);
drive(-12.0, 50.0, 3.0);
```

---

### `turn`
```cpp
bool turn(double angle_deg, double speed_pct = 100.0, double timeout_s = 0.0);
```
Turns in place by a relative angle.
- `angle_deg`: Relative angle in degrees (`+90.0` = right, `-90.0` = left).
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (default `0.0`).

**Example:**
```cpp
turn(90.0);
turn(-90.0, 50.0);
```

---

### `turn_to`
```cpp
bool turn_to(double heading_deg, double speed_pct = 100.0, double timeout_s = 0.0);
```
Turns in place to an absolute field heading.
- `heading_deg`: Target heading in degrees relative to the field `0` degree reference.
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (default `0.0`).

**Example:**
```cpp
turn_to(180.0);
turn_to(45.0, 60.0);
```

---

## Curved Motions

### `curve_drive` / `bdrive` / `bezier_drive`
```cpp
bool curve_drive(double forward_in, double lateral_in, double end_heading_deg,
                 double speed_pct = 100.0, double timeout_s = 0.0);

bool bdrive(double forward_in, double right_in, double end_heading_deg,
            double speed_pct = 100.0, double timeout_s = 0.0);

bool bezier_drive(double forward_in, double right_in, double end_heading_deg,
                  double speed_pct = 100.0, double timeout_s = 0.0);
```
Executes a curved Bezier drive to a relative target pose. (`curve_drive` and `bdrive` are aliases for `bezier_drive`.)
- `forward_in`: Forward displacement in inches.
- `lateral_in` / `right_in`: Lateral (sideways) displacement in inches.
- `end_heading_deg`: Target ending heading in degrees.
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (default `0.0`).

**Example:**
```cpp
curve_drive(24.0, 12.0, 45.0);
bdrive(24.0, 12.0, 45.0, 60.0);
```

---

## Drivetrain Stop

### `sdrive`
```cpp
void sdrive();
```
Actively stops and holds all 4 drivetrain motors using motor brake mode.

**Example:**
```cpp
sdrive();
```
