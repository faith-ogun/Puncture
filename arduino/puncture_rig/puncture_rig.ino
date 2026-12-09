/*
 * puncture_rig.ino - the Arduino Uno side of Puncture: drives the needle and reads the force.
 *
 * QNX decides; the Uno reads, moves and reports. It makes one kind of decision of its own:
 * it halts the needle when something is wrong on its side, whatever QNX is doing.
 *
 * Protocol (qnx/include/puncture_dev.h), over USB serial at 1,000,000 baud through the bridge
 * on the Mac (bridge/bridge.py):
 *   rig -> QNX, once a millisecond:   F <seq> <rig_ms> <force_raw> <piezo_raw> <rig_state>
 *   QNX -> rig, one line per command:  N <seq> <CMD> <arg>
 *                                      CMD: SPEED (0..100), STOP, RESUME, HB (heartbeat), HOME
 *   Lines starting "#" are comments: QNX ignores them and the bridge prints them.
 *
 * The rig halts the needle and latches (until RESUME from QNX) when:
 *   - no command line arrives for 150 ms while the needle moves (the cut-out: QNX, the bridge
 *     or the USB link has gone quiet)
 *   - the stop button is pressed
 *   - the force reading passes FORCE_CEILING (a backstop behind the guard's own force limit)
 *   - the needle has travelled TRAVEL_LIMIT_MM from its start
 * It also starts latched after power-up or a reset (opening the USB port resets the Uno).
 *
 * rig_state bits: 1 latched, 2 halted by the cut-out, 4 moving, 8 halted by the stop button.
 *
 * Wiring (Uno):
 *   D9          servo signal. The servo is powered from the 4 x AA pack (6 V), not the Uno;
 *               join the pack's minus to the Uno's GND.
 *   A0          force sensor: FSR from 5V to A0, 10 kOhm from A0 to GND (more force, higher reading)
 *   A1          piezo from A1 to GND, with 1 MOhm across it
 *   D10         stop button to GND (the internal pull-up holds it high)
 *   D6, D7, D8  RGB LED red, green, blue, each through 220 Ohm; the long leg (cathode) to GND
 *   LCD (optional; the kit's Project 11 wiring): RS 12, E 11, D4 5, D5 4, D6 3, D7 2,
 *               with the potentiometer on its contrast pin
 * With nothing wired but USB, the rig still runs: the force reads whatever the open pin picks up,
 * the stop button reads "not pressed" and the servo pin drives nothing.
 *
 * To set on the built rig (Sat 12): SERVO_START_US (the needle raised), SERVO_DIR (which way
 * lowers it) and ARM_MM (horizontal distance from the servo shaft to the needle tip).
 *
 * Demonstration model, not for clinical use.
 */
#include <Servo.h>
#include <LiquidCrystal.h>

#define FW_VERSION       1
#define BAUD             1000000UL
#define TICK_US          1000UL     // one sample a millisecond
#define CUTOUT_MS        150UL      // PUNCTURE_RIG_CUTOUT_MS

// The needle drive
#define SERVO_PIN        9
#define SERVO_START_US   1500       // pulse width with the needle raised; set on the rig
#define SERVO_DIR        (+1)       // +1 or -1: the direction that lowers the needle; set on the rig
#define SERVO_MIN_US     700
#define SERVO_MAX_US     2300
#define US_PER_DEG       10.3f      // the Servo library maps 544..2400 us onto 0..180 degrees
#define ARM_MM           50.0f      // shaft to needle tip, horizontally; set on the rig
#define TOP_MM_S         5.0f       // SPEED 100 = 5 mm/s, as the guard and the fake rig assume
#define TRAVEL_LIMIT_MM  20.0f      // the rig's own backstop on travel from the start

// The sensors and controls
#define FORCE_PIN        A0
#define PIEZO_PIN        A1
#define FORCE_CEILING    1000       // counts (0..1023); the guard's own limit is lower (950)
#define STOP_PIN         10
#define LED_R            6
#define LED_G            7
#define LED_B            8
#define USE_LCD          1

// rig_state bits (RIG_ST_* in puncture_dev.h)
#define ST_LATCHED 0x1
#define ST_CUTOUT  0x2
#define ST_MOVING  0x4
#define ST_BUTTON  0x8

enum Halt { H_NONE, H_POWERUP, H_QNX, H_CUTOUT, H_BUTTON, H_CEILING, H_LIMIT };
static const char *const HALT_NAME[] = { "none", "power-up", "STOP from QNX", "CUT-OUT: no word from QNX for 150 ms",
                                          "stop button", "force ceiling", "travel limit" };

static Servo servo;
#if USE_LCD
static LiquidCrystal lcd(12, 11, 5, 4, 3, 2);
#endif

static bool latched = true;
static uint8_t halted_by = H_POWERUP;
static uint8_t speed_pct = 0;
static float pos_mm = 0.0f;              // needle travel from the start, estimated from the servo command
static int servo_us = SERVO_START_US;
static uint32_t last_line_ms = 0;        // the last valid command line
static uint32_t seq = 0;
static uint32_t next_us = 0;
static int force_raw = 0, piezo_raw = 0;
static uint8_t button_low_ticks = 0;

// Counters, reported every 5 s as a comment line
static uint32_t ticks = 0, late_ticks = 0, lines_in = 0, bad_lines = 0, halts = 0;
static uint32_t last_stats_ms = 0;

static char rx[40];
static uint8_t rx_len = 0;
static bool rx_overflow = false;

static float us_per_mm() { return US_PER_DEG / (ARM_MM * 0.017453293f); }

static void comment(const char *what) {
  Serial.print(F("# "));
  Serial.println(what);
}

static void halt(uint8_t why) {
  bool was = latched;
  latched = true;
  speed_pct = 0;
  if (!was || (why != halted_by && (why == H_BUTTON || why == H_QNX))) {
    halted_by = why;
    halts++;
    char line[64];
    snprintf(line, sizeof(line), "halt: %s at %d.%d mm", HALT_NAME[why], (int)pos_mm, (int)(pos_mm * 10) % 10);
    comment(line);
  }
}

static void set_servo() {
  int us = SERVO_START_US + (int)(SERVO_DIR * pos_mm * us_per_mm() + (SERVO_DIR > 0 ? 0.5f : -0.5f));
  if (us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;
  if (us != servo_us) {
    servo_us = us;
    servo.writeMicroseconds(us);
  }
}

static void command(const char *cmd, long arg) {
  if (!strcmp(cmd, "HB")) {
    return;
  } else if (!strcmp(cmd, "STOP")) {
    halt(H_QNX);
  } else if (!strcmp(cmd, "RESUME")) {
    latched = false;
    halted_by = H_NONE;
    comment("resume");
  } else if (!strcmp(cmd, "HOME")) {
    if (!latched || speed_pct) {
      comment("HOME ignored: the needle is not halted");
      return;
    }
    pos_mm = 0.0f;
    set_servo();
    comment("home: needle raised");
  } else if (!strcmp(cmd, "SPEED")) {
    if (latched) return;      // a halted rig moves only after RESUME
    if (arg < 0) arg = 0;
    if (arg > 100) arg = 100;
    speed_pct = (uint8_t)arg;
  } else {
    bad_lines++;
  }
}

// One received line: "N <seq> <CMD> <arg>". Any valid line resets the cut-out timer.
static void handle_line(char *s) {
  char *tok[4];
  uint8_t n = 0;
  for (char *p = strtok(s, " "); p && n < 4; p = strtok(NULL, " ")) tok[n++] = p;
  if (n != 4 || strcmp(tok[0], "N")) {
    bad_lines++;
    return;
  }
  char *end;
  long arg = strtol(tok[3], &end, 10);
  if (*end) {
    bad_lines++;
    return;
  }
  last_line_ms = millis();
  lines_in++;
  command(tok[2], arg);
}

static void read_serial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rx_len && !rx_overflow) {
        rx[rx_len] = 0;
        handle_line(rx);
      } else if (rx_overflow) {
        bad_lines++;
      }
      rx_len = 0;
      rx_overflow = false;
    } else if (rx_len < sizeof(rx) - 1) {
      rx[rx_len++] = c;
    } else {
      rx_overflow = true;
    }
  }
}

static uint8_t state_bits() {
  uint8_t s = 0;
  if (latched) s |= ST_LATCHED;
  if (latched && halted_by == H_CUTOUT) s |= ST_CUTOUT;
  if (latched && halted_by == H_BUTTON) s |= ST_BUTTON;
  if (!latched && speed_pct > 0) s |= ST_MOVING;
  return s;
}

static void show_led() {
  // green: moving; amber: free but held still; blue: halted by QNX (or waiting after power-up);
  // red: halted by the rig itself (cut-out, button, ceiling, travel limit)
  bool r = false, g = false, b = false;
  if (!latched) {
    g = true;
    r = (speed_pct == 0);
  } else if (halted_by == H_QNX || halted_by == H_POWERUP) {
    b = true;
  } else {
    r = true;
  }
  digitalWrite(LED_R, r);
  digitalWrite(LED_G, g);
  digitalWrite(LED_B, b);
}

#if USE_LCD
// The LCD is slow (about 0.1 ms a character), so one character is written per tick.
static char lcd_text[2][17];
static uint8_t lcd_pos = 0;
static uint32_t lcd_last_ms = 0;

static void lcd_compose() {
  const char *what;
  if (!latched) what = speed_pct ? "MOVING" : "HELD";
  else if (halted_by == H_CUTOUT) what = "CUT-OUT";
  else if (halted_by == H_BUTTON) what = "STOP BUTTON";
  else if (halted_by == H_CEILING) what = "FORCE CEILING";
  else if (halted_by == H_LIMIT) what = "TRAVEL LIMIT";
  else if (halted_by == H_POWERUP) what = "WAITING FOR QNX";
  else what = "STOPPED BY QNX";
  char l0[24], l1[24];
  if (!latched && speed_pct) snprintf(l0, sizeof(l0), "%s %u%%", what, speed_pct);
  else snprintf(l0, sizeof(l0), "%s", what);
  snprintf(l1, sizeof(l1), "F%4d %2d.%d mm", force_raw, (int)pos_mm, (int)(pos_mm * 10) % 10);
  snprintf(lcd_text[0], 17, "%-16s", l0);
  snprintf(lcd_text[1], 17, "%-16s", l1);
}

static void lcd_step() {
  uint32_t ms = millis();
  if (lcd_pos == 0) {
    if (ms - lcd_last_ms < 250) return;
    lcd_last_ms = ms;
    lcd_compose();
  }
  uint8_t row = lcd_pos / 16, col = lcd_pos % 16;
  if (col == 0) lcd.setCursor(0, row);
  lcd.write(lcd_text[row][col]);
  lcd_pos = (lcd_pos + 1) % 32;
}
#endif

static void send_sample() {
  char line[48];
  int n = snprintf(line, sizeof(line), "F %lu %lu %d %d %u\n", (unsigned long)seq, (unsigned long)millis(),
                   force_raw, piezo_raw, state_bits());
  Serial.write((const uint8_t *)line, n);
  seq++;
}

static void tick() {
  ticks++;
  force_raw = analogRead(FORCE_PIN);
  piezo_raw = analogRead(PIEZO_PIN);
  uint32_t ms = millis();

  // The stop button: pressed for 5 ticks in a row (debounced)
  if (digitalRead(STOP_PIN) == LOW) {
    if (button_low_ticks < 5 && ++button_low_ticks == 5) halt(H_BUTTON);
  } else {
    button_low_ticks = 0;
  }
  if (button_low_ticks >= 5 && !latched) halt(H_BUTTON);   // still held after a RESUME

  if (!latched && speed_pct > 0) {
    if (ms - last_line_ms > CUTOUT_MS) {
      halt(H_CUTOUT);
    } else if (force_raw > FORCE_CEILING) {
      halt(H_CEILING);
    } else {
      pos_mm += TOP_MM_S * speed_pct / 100.0f * (TICK_US / 1e6f);
      if (pos_mm >= TRAVEL_LIMIT_MM) {
        pos_mm = TRAVEL_LIMIT_MM;
        halt(H_LIMIT);
      }
      set_servo();
    }
  }

  send_sample();
  show_led();

  if (ms - last_stats_ms >= 5000) {
    last_stats_ms = ms;
    char line[96];
    snprintf(line, sizeof(line), "stats ticks %lu late %lu lines %lu bad %lu halts %lu",
             (unsigned long)ticks, (unsigned long)late_ticks, (unsigned long)lines_in,
             (unsigned long)bad_lines, (unsigned long)halts);
    comment(line);
  }
#if USE_LCD
  lcd_step();
#endif
}

void setup() {
  pinMode(STOP_PIN, INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  servo.attach(SERVO_PIN, 544, 2400);
  servo.writeMicroseconds(SERVO_START_US);
  Serial.begin(BAUD);
#if USE_LCD
  lcd.begin(16, 2);
  lcd.print("Puncture rig");
#endif
  char line[64];
  snprintf(line, sizeof(line), "puncture rig ready: firmware %d, latched until RESUME", FW_VERSION);
  comment(line);
  next_us = micros();
  last_stats_ms = millis();
}

void loop() {
  read_serial();
  uint32_t now = micros();
  int32_t behind = (int32_t)(now - next_us);
  if (behind < 0) return;
  if (behind > (int32_t)TICK_US) late_ticks++;
  if (behind > 5 * (int32_t)TICK_US) next_us = now;   // far behind: start the schedule again
  next_us += TICK_US;
  tick();
}
