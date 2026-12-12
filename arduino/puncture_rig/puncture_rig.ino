/*
 * puncture_rig.ino - the Arduino Uno side of Puncture: drives the needle and reads the force.
 *
 * QNX decides; the Uno reads, moves and reports. It makes one kind of decision of its own:
 * it halts the needle when something is wrong on its side, whatever QNX is doing.
 *
 * Protocol (qnx/include/puncture_dev.h), over USB serial at 1,000,000 baud through the bridge
 * on the Mac (bridge/bridge.py):
 *   rig -> QNX, once a millisecond:   F <seq> <rig_ms> <force_raw> <piezo_raw> <rig_state> *XXXX
 *   QNX -> rig, one line per command:  N <seq> <CMD> <arg> *XXXX
 *                                      CMD: SPEED (0..100), STOP, RESUME, HB (heartbeat), HOME
 *                                      and, from the Mac's set-up tool only, ZERO (below)
 *   " *XXXX" is a check: the Fletcher-16 sum of the text before it, in hex. A command line whose
 *   check fails is dropped and counted, and does not reset the cut-out. (On 10 Dec 2026 this Uno
 *   R3's USB chip swapped chunks of text between the two directions when both were busy: about
 *   1 command line in 7 arrived garbled.) QNX restates its command every 20 ms, so a dropped
 *   line is put right by the next one, and the cut-out needs 7 bad lines in a row to fire.
 *   Lines starting "#" are comments: QNX ignores them and the bridge prints them.
 *
 * HOME (only while halted, the needle still and the stop button not held) raises the needle to
 * its start slowly, at HOME_MM_S, and says "# home: raising the needle", then
 * "# home: needle raised" when it gets there. The rig reports "at the start" (rig_state 16) only
 * then. STOP does not interrupt the rise (QNX restates STOP every 20 ms while latched); the stop
 * button pauses it ("# home paused: stop button") and a later HOME continues it; RESUME cancels it.
 *
 * The start (the servo pulse with the needle raised) is saved on the Uno (EEPROM) and restored
 * at every boot, so after a reset the servo holds the arm where it already rests. A hobby servo
 * has no position feedback: a start written anywhere else makes the arm snap there.
 * ZERO <tenths> sets it: "make the start tenths/10 mm above where the needle is now". Accepted
 * only while halted, not rising, the needle still and the stop button not held, for 0..300
 * tenths. The Mac restates the line with the same <seq> until "# start set: <us> us" comes back,
 * and a ZERO whose <seq> matches the last one applied is only acknowledged again (ZERO is not
 * idempotent). The servo does not move at that instant; with tenths above 0 the needle then rises
 * slowly to the new start. A start the servo cannot reach, at the start or TRAVEL_LIMIT_MM below
 * it, is refused with a "# ZERO refused: ..." comment. QNX never sends ZERO.
 *
 * The rig halts the needle and latches (until RESUME from QNX) when:
 *   - no command line arrives for 150 ms while the needle moves (the cut-out: QNX, the bridge
 *     or the USB link has gone quiet)
 *   - the stop button is pressed
 *   - the force reading passes FORCE_CEILING (a backstop behind the guard's own force ceiling)
 *   - the needle has travelled TRAVEL_LIMIT_MM from its start
 * It also starts latched after power-up or a reset (opening the USB port resets the Uno).
 *
 * rig_state bits: 1 latched, 2 halted by the cut-out, 4 moving, 8 halted by the stop button,
 * 16 at the start position (the guard arms only then: a HOME can be garbled on the way too),
 * 32 rising to the start after HOME or ZERO (for the Mac's set-up tool, since comments carry no
 * check; QNX ignores it).
 *
 * Wiring (Uno):
 *   D9          servo signal. The servo is powered from the 4 x AA pack (6 V), not the Uno;
 *               join the pack's minus to the Uno's GND.
 *   A0          force sensor: FSR from 5V to A0, 1 kOhm from A0 to GND (more force, higher reading;
 *               1 kOhm since 11 Dec 2026, keeping needle forces in the middle of the range)
 *   A1          piezo from A1 to GND, with 1 MOhm across it
 *   D10         stop button to GND (the internal pull-up holds it high)
 *   D6, D7, D8  RGB LED red, green, blue, each through 220 Ohm; the long leg (cathode) to GND
 *   LCD (optional; the kit's Project 11 wiring): RS 12, E 11, D4 5, D5 4, D6 3, D7 2,
 *               with the potentiometer on its contrast pin
 * With nothing wired but USB, the rig still runs: the force reads whatever the open pin picks up,
 * the stop button reads "not pressed" and the servo pin drives nothing.
 *
 * Set on the built rig: SERVO_DIR -1 (10 Dec), ARM_MM 73 (12 Dec), the start saved in EEPROM. ARM_MM (the distance
 * from the servo shaft's centre to the needle hub). The start is set on the rig with
 * bridge/rig_setup.py (find, nudge) and saved on the Uno; SERVO_START_US is used only until then.
 *
 * Demonstration model, not for clinical use.
 */
#include <Servo.h>
#include <LiquidCrystal.h>
#include <EEPROM.h>

#define FW_VERSION       2
#ifndef BAUD
#define BAUD             1000000UL
#endif
#define TICK_US          1000UL     // one sample a millisecond
#define CUTOUT_MS        150UL      // PUNCTURE_RIG_CUTOUT_MS

// The needle drive
#define SERVO_PIN        9
#define SERVO_START_US   1500       // the start until one is saved on the Uno (ZERO, from rig_setup.py)
#define SERVO_DIR        (-1)       // +1 or -1: the direction that lowers the needle; -1 on the built rig (10 Dec: +1 turned the horn away from the hoop)
#define SERVO_MIN_US     700
#define SERVO_MAX_US     2400
#define US_PER_DEG       10.3f      // the Servo library maps 544..2400 us onto 0..180 degrees
#define ARM_MM           73.0f      // shaft centre to the needle hub, measured on the rig (12 Dec 2026)
#define TOP_MM_S         5.0f       // SPEED 100 = 5 mm/s, as the guard and the fake rig assume
#define TRAVEL_LIMIT_MM  80.0f      // the rig's own backstop on travel from the start
#define HOME_MM_S        8.0f       // HOME raises the needle this fast (20 mm takes 2.5 s, inside the guard's ARM wait)
#define ZERO_MAX_TENTHS  300        // ZERO sets the start at most 30.0 mm above the needle
#define START_MAGIC      0x5053     // marks a saved start in EEPROM

// The sensors and controls
#define FORCE_PIN        A0
#define PIEZO_PIN        A1
#define FORCE_CEILING    1000       // counts (0..1023); the guard's own ceiling is lower (600 since 11 Dec 2026)
#define STOP_PIN         10
#define LED_R            6
#define LED_G            7
#define LED_B            8
#ifndef USE_LCD
#define USE_LCD          1          // 0 if no LCD is fitted: each character costs a tick about 0.25 ms
#endif

// rig_state bits (RIG_ST_* in puncture_dev.h)
#define ST_LATCHED 0x1
#define ST_CUTOUT  0x2
#define ST_MOVING  0x4
#define ST_BUTTON  0x8
#define ST_AT_START 0x10
#define ST_RISING  0x20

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
static int start_us = SERVO_START_US;    // the pulse with the needle at its start; loaded from EEPROM
static int servo_us = SERVO_START_US;
static bool homing = false;              // HOME is raising the needle (only while latched)
static bool zero_seq_set = false;        // the <seq> of the last ZERO applied, so a restated one is not applied twice
static uint32_t zero_seq = 0;
static uint32_t last_line_ms = 0;        // the last valid command line
static uint32_t seq = 0;
static uint32_t next_us = 0;
static int force_raw = 0, piezo_raw = 0;
static uint8_t button_low_ticks = 0;

// Counters, reported every 5 s as a comment line
static uint32_t ticks = 0, late_ticks = 0, lines_in = 0, bad_lines = 0, halts = 0;
static uint32_t worst_us = 0;   // the latest a tick started in this stats window, in microseconds
static uint32_t busy_us = 0;    // the longest a tick took in this stats window, in microseconds
static uint32_t gap_ms = 0;     // the longest time between two valid command lines in this window
static uint32_t last_stats_ms = 0;

static char rx[40];
static uint8_t rx_len = 0;
static bool rx_overflow = false;

static float us_per_mm() { return US_PER_DEG / (ARM_MM * 0.017453293f); }

static void comment(const char *what) {
  Serial.print(F("# "));
  Serial.println(what);
}

// The same for fixed text kept in flash (F("...")): on the Uno, plain string literals use RAM.
static void comment(const __FlashStringHelper *what) {
  Serial.print(F("# "));
  Serial.println(what);
}

// A halt keeps its first reason: QNX restates STOP every 20 ms, and that must not hide a
// cut-out on the LED, the LCD or in rig_state. Only a press of the stop button overrides it.
static void halt(uint8_t why) {
  bool was = latched;
  latched = true;
  speed_pct = 0;
  if (!was || (why == H_BUTTON && halted_by != H_BUTTON)) {
    halted_by = why;
    halts++;
    char line[64];
    snprintf(line, sizeof(line), "halt: %s at %d.%d mm", HALT_NAME[why], (int)pos_mm, (int)(pos_mm * 10) % 10);
    comment(line);
  }
}

// The pulse change for mm of lowering, rounded to the nearest microsecond.
static int lower_us(float mm) {
  return (int)(SERVO_DIR * mm * us_per_mm() + (SERVO_DIR > 0 ? 0.5f : -0.5f));
}

static void set_servo() {
  int us = start_us + lower_us(pos_mm);
  if (us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;
  if (us != servo_us) {
    servo_us = us;
    servo.writeMicroseconds(us);
  }
}

// The saved start, at EEPROM address 0. A blank or foreign EEPROM fails the magic or the check.
struct SavedStart {
  uint16_t magic;
  int16_t us;
  uint16_t check;
};

static uint16_t start_check(int16_t us) { return (uint16_t)~(START_MAGIC + (uint16_t)us); }

static void load_start() {
  SavedStart s;
  EEPROM.get(0, s);
  if (s.magic == START_MAGIC && s.check == start_check(s.us) && s.us >= SERVO_MIN_US && s.us <= SERVO_MAX_US) {
    start_us = s.us;
  } else {
    start_us = SERVO_START_US;
  }
}

static void save_start() {
  SavedStart s = { START_MAGIC, (int16_t)start_us, start_check((int16_t)start_us) };
  EEPROM.put(0, s);   // rewrites only the bytes that changed, about 3.3 ms each; set-up only
}

static bool button_held() { return button_low_ticks >= 5; }

static void say_start_set() {
  Serial.print(F("# start set: "));
  Serial.print(start_us);
  Serial.println(F(" us"));
}

// ZERO <tenths>: make the start tenths/10 mm above where the needle is now (see the top).
static void zero(long tenths, uint32_t line_seq) {
  if (zero_seq_set && line_seq == zero_seq) {   // the Mac restating a ZERO already applied
    say_start_set();
    return;
  }
  const __FlashStringHelper *why = NULL;
  int new_start = 0;
  float mm = tenths * 0.1f;
  if (!latched || speed_pct) {
    why = F("the needle is not halted");
  } else if (homing) {
    why = F("the needle is still rising");
  } else if (button_held()) {
    why = F("stop button held");
  } else if (tenths < 0 || tenths > ZERO_MAX_TENTHS) {
    why = F("0 to 300 tenths of a mm only");
  } else {
    // start_us + SERVO_DIR * (pos_mm - mm) * us_per_mm(), arranged so that set_servo() below
    // rounds back to exactly the pulse the servo has now: the needle does not move.
    new_start = servo_us - lower_us(mm);
    int deepest = new_start + lower_us(TRAVEL_LIMIT_MM);
    if (new_start < SERVO_MIN_US || new_start > SERVO_MAX_US || deepest < SERVO_MIN_US || deepest > SERVO_MAX_US) {
      why = F("beyond the servo's range");
    }
  }
  if (why) {
    Serial.print(F("# ZERO refused: "));
    Serial.println(why);
    return;
  }
  start_us = new_start;
  pos_mm = mm;
  zero_seq = line_seq;
  zero_seq_set = true;
  set_servo();     // the same pulse as before
  save_start();    // blocks a few ms; acceptable while latched, during set-up
  say_start_set();
  if (tenths > 0) {
    homing = true;
    comment(F("home: raising the needle"));
  }
}

static void command(const char *cmd, long arg, uint32_t line_seq) {
  if (!strcmp(cmd, "HB")) {
    return;
  } else if (!strcmp(cmd, "STOP")) {
    halt(H_QNX);   // does not interrupt a HOME's rise: QNX restates STOP every 20 ms while latched
  } else if (!strcmp(cmd, "RESUME")) {
    latched = false;
    halted_by = H_NONE;
    if (homing) {
      homing = false;
      comment(F("home stopped: RESUME"));
    }
    comment(F("resume"));
  } else if (!strcmp(cmd, "HOME")) {
    if (!latched || speed_pct) {
      comment(F("HOME ignored: the needle is not halted"));
      return;
    }
    if (button_held()) {
      comment(F("HOME ignored: stop button held"));
      return;
    }
    if (pos_mm <= 0.0f) {
      pos_mm = 0.0f;
      homing = false;
      set_servo();
      comment(F("home: needle raised"));
    } else if (!homing) {   // a HOME restated while the needle rises changes nothing
      homing = true;
      comment(F("home: raising the needle"));
    }
  } else if (!strcmp(cmd, "ZERO")) {
    zero(arg, line_seq);
  } else if (!strcmp(cmd, "SPEED")) {
    if (latched) return;      // a halted rig moves only after RESUME
    if (arg < 0) arg = 0;
    if (arg > 100) arg = 100;
    speed_pct = (uint8_t)arg;
  } else {
    bad_lines++;
  }
}

// The line check: Fletcher-16 of the text, as in puncture_dev.h.
static uint16_t fletcher16(const char *s, uint8_t n) {
  uint16_t a = 0, b = 0;
  for (uint8_t i = 0; i < n; i++) {
    a += (uint8_t)s[i];
    if (a >= 255) a -= 255;
    b += a;
    if (b >= 255) b -= 255;
  }
  return (b << 8) | a;
}

// If s ends in a valid " *XXXX", cut it off and return true.
static bool check_line(char *s) {
  uint8_t n = strlen(s);
  if (n < 6 || s[n - 6] != ' ' || s[n - 5] != '*') return false;
  uint16_t v = 0;
  for (uint8_t i = n - 4; i < n; i++) {
    char c = s[i];
    uint8_t d;
    if (c >= '0' && c <= '9') d = c - '0';
    else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
    else return false;
    v = (v << 4) | d;
  }
  if (v != fletcher16(s, n - 6)) return false;
  s[n - 6] = 0;
  return true;
}

// One received line: "N <seq> <CMD> <arg> *XXXX". Any valid line resets the cut-out timer.
static uint8_t bad_shown = 0;   // bad lines echoed in this stats window (at most 3)

static void report_bad(const char *s) {
  bad_lines++;
  if (bad_shown >= 3) return;
  bad_shown++;
  Serial.print(F("# bad line: \""));
  for (const char *p = s; *p; p++) {
    if (*p >= 32 && *p < 127) Serial.write(*p);
    else { Serial.print('\\'); Serial.print((uint8_t)*p, HEX); }
  }
  Serial.println('"');
}

static void handle_line(char *s) {
  char raw[sizeof(rx)];
  strncpy(raw, s, sizeof(raw));
  raw[sizeof(raw) - 1] = 0;
  if (!check_line(s)) {
    report_bad(raw);
    return;
  }
  char *tok[4];
  uint8_t n = 0;
  for (char *p = strtok(s, " "); p && n < 4; p = strtok(NULL, " ")) tok[n++] = p;
  if (n != 4 || strcmp(tok[0], "N")) {
    report_bad(raw);
    return;
  }
  char *end;
  long arg = strtol(tok[3], &end, 10);
  if (*end) {
    report_bad(raw);
    return;
  }
  uint32_t line_seq = strtoul(tok[1], NULL, 10);   // used only by ZERO
  uint32_t now_ms = millis();
  if (lines_in && now_ms - last_line_ms > gap_ms) gap_ms = now_ms - last_line_ms;
  last_line_ms = now_ms;
  lines_in++;
  command(tok[2], arg, line_seq);
}

static void read_serial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rx_len && !rx_overflow) {
        rx[rx_len] = 0;
        handle_line(rx);
      } else if (rx_overflow) {
        rx[rx_len] = 0;
        report_bad(rx);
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
  if (pos_mm <= 0.0f && !homing) s |= ST_AT_START;
  if (homing) s |= ST_RISING;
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
// The LCD is slow (about 0.25 ms a character, the library's fixed delays), so its text is
// prepared on a tick of its own and then written one character every fourth tick: the three
// ticks between absorb the cost and no tick starts late. 32 characters take about 130 ms.
// (Measured 10 Dec on the Uno: writing a character on every tick made 979 of 10,000 ticks
// start over 1 ms late, worst 2.98 ms.)
static char lcd_text[2][17];
static uint8_t lcd_pos = 0;
static uint32_t lcd_last_ms = 0;

static void lcd_compose() {
  const char *what;
  if (!latched) what = speed_pct ? "MOVING" : "HELD";
  else if (homing) what = "RAISING";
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

static bool lcd_ready = false;

static void lcd_step() {
  if (ticks & 3) return;
  if (lcd_pos == 0 && !lcd_ready) {
    uint32_t ms = millis();
    if (ms - lcd_last_ms < 250) return;
    lcd_last_ms = ms;
    lcd_compose();
    lcd_ready = true;
    return;
  }
  uint8_t row = lcd_pos / 16, col = lcd_pos % 16;
  if (col == 0) lcd.setCursor(0, row);
  lcd.write(lcd_text[row][col]);
  lcd_pos = (lcd_pos + 1) % 32;
  if (lcd_pos == 0) lcd_ready = false;
}
#endif

// The sample line is built by hand, without snprintf: printing a 32-bit number in decimal
// needs long division, which is slow on this 8-bit processor, and the cost grows with each
// digit. (Measured 10 Dec: with snprintf, ticks began to run late once seq reached five
// digits.) So seq and rig_ms are kept as decimal text and counted up in place.
// Each is the number's digits, most significant first, with its length in [10].
static char seq_txt[11] = {'0', 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
static char ms_txt[11] = {'0', 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
static uint32_t ms_sent = 0;

static void dec_set(char *t, uint32_t v) {   // the slow way; rarely needed
  char tmp[10];
  uint8_t i = 0;
  do { tmp[i++] = '0' + v % 10; v /= 10; } while (v);
  t[10] = i;
  for (uint8_t j = 0; j < i; j++) t[j] = tmp[i - 1 - j];
}

static void dec_inc(char *t) {
  for (int8_t i = t[10] - 1; i >= 0; i--) {
    if (t[i] != '9') { t[i]++; return; }
    t[i] = '0';
  }
  memmove(t + 1, t, t[10]);   // 999 -> 1000
  t[0] = '1';
  t[10]++;
}

static char *put_dec(char *p, const char *t) {
  memcpy(p, t, t[10]);
  return p + t[10];
}

static char *put_small(char *p, uint16_t v) {   // 0..9999, by subtraction
  static const uint16_t place[3] = {1000, 100, 10};
  bool started = false;
  for (uint8_t k = 0; k < 3; k++) {
    uint8_t q = 0;
    while (v >= place[k]) { v -= place[k]; q++; }
    if (q || started) { *p++ = '0' + q; started = true; }
  }
  *p++ = '0' + v;
  return p;
}

static void send_sample() {
  static const char HEX_DIGIT[] = "0123456789ABCDEF";
  uint32_t ms = millis();
  uint32_t dt = ms - ms_sent;
  if (dt <= 8 && ms >= ms_sent) {
    while (dt--) dec_inc(ms_txt);
  } else {
    dec_set(ms_txt, ms);
  }
  ms_sent = ms;

  char line[56];
  char *p = line;
  *p++ = 'F'; *p++ = ' ';
  p = put_dec(p, seq_txt); *p++ = ' ';
  p = put_dec(p, ms_txt); *p++ = ' ';
  p = put_small(p, (uint16_t)force_raw); *p++ = ' ';
  p = put_small(p, (uint16_t)piezo_raw); *p++ = ' ';
  p = put_small(p, state_bits());
  uint16_t c = fletcher16(line, p - line);
  *p++ = ' '; *p++ = '*';
  *p++ = HEX_DIGIT[c >> 12]; *p++ = HEX_DIGIT[(c >> 8) & 15];
  *p++ = HEX_DIGIT[(c >> 4) & 15]; *p++ = HEX_DIGIT[c & 15];
  *p++ = '\n';
  Serial.write((const uint8_t *)line, p - line);

  seq++;
  if (seq == 0) dec_set(seq_txt, 0); else dec_inc(seq_txt);
}

static void tick() {
  uint32_t t_start = micros();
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

  if (latched && homing) {
    // HOME raises the needle slowly; the stop button pauses it, and a later HOME continues it.
    if (button_held()) {
      homing = false;
      comment(F("home paused: stop button"));
    } else {
      pos_mm -= HOME_MM_S * (TICK_US / 1e6f);
      if (pos_mm <= 0.0f) {
        pos_mm = 0.0f;
        homing = false;
        comment(F("home: needle raised"));
      }
      set_servo();
    }
  } else if (!latched && speed_pct > 0) {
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
    char line[160];
    snprintf(line, sizeof(line), "stats ticks %lu late %lu worst %lu us busy %lu us lines %lu bad %lu halts %lu gap %lu ms",
             (unsigned long)ticks, (unsigned long)late_ticks, (unsigned long)worst_us, (unsigned long)busy_us,
             (unsigned long)lines_in,
             (unsigned long)bad_lines, (unsigned long)halts, (unsigned long)gap_ms);
    comment(line);
    worst_us = 0;
    busy_us = 0;
    gap_ms = 0;
    bad_shown = 0;
    return;   // the stats line itself is slow (long division); it is not counted as tick work
  }
#if USE_LCD
  lcd_step();
#endif
  uint32_t took = micros() - t_start;
  if (took > busy_us) busy_us = took;
}

void setup() {
  pinMode(STOP_PIN, INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  // The saved start, before the servo's first pulse: the arm was left there, so it does not move.
  // Written before attach() too, so that first pulse is already the start (the library's
  // default is 1500 us; unattached, it clamps to 544..2400 us, the same range as attach below).
  load_start();
  servo_us = start_us;
  servo.writeMicroseconds(start_us);
  servo.attach(SERVO_PIN, 544, 2400);
  servo.writeMicroseconds(start_us);
  Serial.begin(BAUD);
#if USE_LCD
  lcd.begin(16, 2);
  lcd.print("Puncture rig");
#endif
  char line[80];
  snprintf_P(line, sizeof(line), PSTR("puncture rig ready: firmware %d, start %d us, latched until RESUME"), FW_VERSION, start_us);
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
  if ((uint32_t)behind > worst_us) worst_us = behind;
  if (behind > 5 * (int32_t)TICK_US) next_us = now;   // far behind: start the schedule again
  next_us += TICK_US;
  tick();
}
