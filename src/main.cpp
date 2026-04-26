#include <Arduino.h>

// ---------- Pin map (per schematic; ATmega32U4 / Pro Micro) ----------
static const uint8_t RX_LED          = 17;
static const uint8_t TX_LED          = 30;
static const uint8_t BATTERY_V_IN    = A0;   // D18
static const uint8_t TEMPSENSE_IN    = A1;   // D19
static const uint8_t FIELD_CURRENT_IN= A2;   // D20
static const uint8_t WARN_LED_CTL    = 3;    // D3 -> Q3 gate; HIGH = dash warning LED on
static const uint8_t FIELDCOIL_CTL   = 2;    // D2 -> Q1 gate (field coil low-side)
// D2 on ATmega32U4 is PD1 -- used by the soft-PWM ISR below.

// ---------- Sense scaling ----------
// Battery divider R1=36k / R2=15k -> Vadc = Vbatt * 15/51
// Counts = Vadc/5 * 1023  ->  counts/V = 1023*15/(51*5) = 60.2112
static const float VBATT_COUNTS_PER_VOLT = 60.2112f;

// ACS723LLCTR-10AU: 400 mV/A, 0.5 V offset at 0 A (unidirectional)
// 5V / 1023 = 4.887 mV/count  ->  A/count = 0.004887 / 0.400 = 0.01222
static const float IFLD_OFFSET_COUNTS = 102.0f;   // 0.5 V
static const float IFLD_A_PER_COUNT   = 0.01222f;

// Thermistor: 10k NTC, 10k series to VCC, B=4072, R0=10k @ 25 C
static const float NTC_R0       = 10000.0f;
static const float NTC_B        = 4072.0f;
static const float NTC_R_SERIES = 10000.0f;
static const float NTC_T0_K     = 298.15f;

// ---------- Regulation setpoint (lead-acid, temp compensated) ----------
// Typical flooded/AGM: ~14.4 V @ 25 C, slope -18 mV/C referenced to battery temp.
static const float VSET_25C     = 14.2f;
static const float VSET_TC_VperC= -0.018f;
static const float VSET_MIN     = 13.2f;   // hot clamp
static const float VSET_MAX     = 15.0f;   // cold clamp

// ---------- Safety ----------
static const float VBATT_UVLO      = 11.5f;   // engine-off lockout
static const float VBATT_OVP       = 16.0f;   // runaway cutoff
static const float IFLD_MAX        = 5.0f;    // hard cutoff
static const float IFLD_FOLDBACK   = 4.0f;    // soft limit
static const float TEMP_FOLDBACK_C = 90.0f;
static const float TEMP_SHUTDOWN_C = 110.0f;

// ---------- PI gains (start conservative; tune on bench) ----------
static float KP                = 25.0f;   // %duty per volt of error
static float KI                = 40.0f;   // %duty per (V*s)
static const float I_CLAMP     = 60.0f;   // anti-windup on integral term
static const uint16_t LOOP_MS  = 20;
static const uint16_t TEMP_MS  = 500;     // temp/current update period

// ---------- Runtime mode / overrides (set via serial) ----------
enum Mode : uint8_t { MODE_AUTO, MODE_MANUAL, MODE_DISABLED };
static Mode      mode             = MODE_AUTO;
static uint8_t   manual_duty      = 0;
static float     vset_override    = 0.0f;     // 0 = use temp-comp setpoint
static uint16_t  telem_period_ms  = 500;
static bool      fast_log         = false;    // 50 Hz Vbatt-only log

// =============================================================
// Software PWM on D2 (PD1) -- 100 Hz, 1% resolution via Timer1
// =============================================================
static volatile uint8_t pwm_duty    = 0;
static volatile uint8_t pwm_counter = 0;

ISR(TIMER1_COMPA_vect) {
    uint8_t c = pwm_counter + 1;
    if (c >= 100) c = 0;
    pwm_counter = c;
    if (c < pwm_duty) PORTD |=  (1 << PD1);
    else              PORTD &= ~(1 << PD1);
}

static void pwmInit() {
    // CTC, prescaler 8, TOP=199 -> 16MHz/8/200 = 10 kHz tick -> 100 Hz PWM
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);
    OCR1A  = 199;
    TIMSK1 = (1 << OCIE1A);
}

static void pwmSet(uint8_t duty) {
    if (duty > 100) duty = 100;
    uint8_t s = SREG; cli();
    pwm_duty = duty;
    SREG = s;
}

// =============================================================
// Sensor reads
// =============================================================
static float readBatteryVoltage() {
    // Two reads: first to switch MUX, second is settled.
    (void)analogRead(BATTERY_V_IN);
    int x = analogRead(BATTERY_V_IN);
    return (float)x / VBATT_COUNTS_PER_VOLT;
}

static float readFieldCurrent() {
    (void)analogRead(FIELD_CURRENT_IN);
    int x = analogRead(FIELD_CURRENT_IN);
    float i = ((float)x - IFLD_OFFSET_COUNTS) * IFLD_A_PER_COUNT;
    if (i < 0) i = 0;
    return i;
}

static float temp_last_c = 25.0f;

static void temperatureTask(uint32_t now) {
    static uint32_t last = 0;
    if (now - last < TEMP_MS) return;
    last = now;

    (void)analogRead(TEMPSENSE_IN);
    int x = analogRead(TEMPSENSE_IN);
    float vadc = (5.0f / 1023.0f) * (float)x;
    float r_ntc = (vadc <= 0.001f) ? 1e9f : NTC_R_SERIES * (5.0f - vadc) / vadc;
    float lnR = logf(r_ntc / NTC_R0);
    float tK  = 1.0f / ((lnR / NTC_B) + (1.0f / NTC_T0_K));
    temp_last_c = tK - 273.15f;
}

static float tempC()    { return temp_last_c; }
static float tempF()    { return temp_last_c * 1.8f + 32.0f; }

// =============================================================
// Setpoint (temperature compensated to battery/ambient sensor)
// =============================================================
static float targetVoltage(float t_c) {
    if (vset_override > 0.0f) return vset_override;
    float v = VSET_25C + VSET_TC_VperC * (t_c - 25.0f);
    if (v < VSET_MIN) v = VSET_MIN;
    if (v > VSET_MAX) v = VSET_MAX;
    return v;
}

// =============================================================
// Control loop
// =============================================================
static float    integ      = 0.0f;
static uint32_t last_loop  = 0;
static uint32_t last_print = 0;

static void controlTask(uint32_t now) {
    if (now - last_loop < LOOP_MS) return;
    float dt = (now - last_loop) * 0.001f;
    last_loop = now;

    float vbat = readBatteryVoltage();
    float ifld = readFieldCurrent();
    float tC   = tempC();
    float vset = targetVoltage(tC);

    // Dash warning LED: on when engine isn't running, off when it is.
    // Hysteresis around battery rest voltage so the LED doesn't flicker
    // when the field current foldback briefly dips the bus at high RPM.
    static bool engine_running = false;
    if (vbat > 13.0f)      engine_running = true;
    else if (vbat < 12.5f) engine_running = false;
    digitalWrite(WARN_LED_CTL, engine_running ? LOW : HIGH);

    if (fast_log) {
        // High-rate single-line CSV: t_ms,vbat,ifld,duty
        Serial.print(now);     Serial.print(',');
        Serial.print(vbat, 3); Serial.print(',');
        Serial.print(ifld, 3); Serial.print(',');
        Serial.println(pwm_duty);
    }

    // --- Manual / disabled modes bypass the PI loop ---
    if (mode == MODE_DISABLED) {
        integ = 0.0f;
        pwmSet(0);
        digitalWrite(TX_LED, LOW);
        return;
    }
    if (mode == MODE_MANUAL) {
        // Still enforce hard cutoffs for safety.
        if (vbat > VBATT_OVP || ifld > IFLD_MAX || tC > TEMP_SHUTDOWN_C) {
            pwmSet(0);
            digitalWrite(TX_LED, LOW);
            return;
        }
        pwmSet(manual_duty);
        digitalWrite(TX_LED, manual_duty > 0 ? HIGH : LOW);
        return;
    }

    // --- Hard safety: disable field ---
    bool shutdown = false;
    if (vbat < VBATT_UVLO)        shutdown = true;   // engine off
    if (vbat > VBATT_OVP)         shutdown = true;   // runaway
    if (ifld > IFLD_MAX)          shutdown = true;   // MOSFET protect
    if (tC   > TEMP_SHUTDOWN_C)   shutdown = true;

    if (shutdown) {
        integ = 0.0f;
        pwmSet(0);
        digitalWrite(TX_LED, LOW);
        return;
    }

    // --- PI on voltage error ---
    float err = vset - vbat;
    integ += err * dt * KI;
    if (integ >  I_CLAMP) integ =  I_CLAMP;
    if (integ < -I_CLAMP) integ = -I_CLAMP;

    float duty_f = KP * err + integ;

    // --- Foldback: current soft limit ---
    if (ifld > IFLD_FOLDBACK) {
        float over = ifld - IFLD_FOLDBACK;
        duty_f -= over * 50.0f;   // pull back ~50% per amp of overage
    }

    // --- Foldback: temperature soft limit ---
    if (tC > TEMP_FOLDBACK_C) {
        float span = TEMP_SHUTDOWN_C - TEMP_FOLDBACK_C;
        float k    = 1.0f - (tC - TEMP_FOLDBACK_C) / span;
        if (k < 0) k = 0;
        duty_f *= k;
    }

    // --- Clamp + anti-windup ---
    if (duty_f < 0.0f) {
        if (err < 0.0f) integ -= err * dt * KI;   // undo wind-down
        duty_f = 0.0f;
    } else if (duty_f > 100.0f) {
        if (err > 0.0f) integ -= err * dt * KI;   // undo wind-up
        duty_f = 100.0f;
    }

    pwmSet((uint8_t)(duty_f + 0.5f));
    digitalWrite(TX_LED, duty_f > 1.0f ? HIGH : LOW);

    // --- Telemetry ---
    if (!fast_log && telem_period_ms > 0 && now - last_print >= telem_period_ms) {
        last_print = now;
        Serial.print(F("Vbat=")); Serial.print(vbat, 2);
        Serial.print(F(" Vset=")); Serial.print(vset, 2);
        Serial.print(F(" Ifld=")); Serial.print(ifld, 2);
        Serial.print(F(" T=")); Serial.print(tC, 1);
        Serial.print(F("C duty=")); Serial.print((int)(duty_f + 0.5f));
        Serial.println('%');
    }
}

// =============================================================
// Serial command parser
// =============================================================
static char    cmd_buf[40];
static uint8_t cmd_len = 0;

static void printHelp() {
    Serial.println(F("--- MGB voltage regulator ---"));
    Serial.println(F("h, ?         help"));
    Serial.println(F("s            status snapshot"));
    Serial.println(F("a            AUTO mode (PI control)"));
    Serial.println(F("d <0-100>    MANUAL duty override (open loop)"));
    Serial.println(F("x            DISABLE (force duty=0)"));
    Serial.println(F("v <volts>    setpoint override (auto mode); 0 = temp-comp"));
    Serial.println(F("kp <f>       set Kp"));
    Serial.println(F("ki <f>       set Ki"));
    Serial.println(F("g            print gains"));
    Serial.println(F("i            clear integrator"));
    Serial.println(F("m <ms>       telemetry period (0=off)"));
    Serial.println(F("f            toggle 50 Hz fast CSV log"));
}

static const char* modeName() {
    switch (mode) {
        case MODE_AUTO:     return "AUTO";
        case MODE_MANUAL:   return "MANUAL";
        case MODE_DISABLED: return "DISABLED";
    }
    return "?";
}

static void printStatus() {
    Serial.print(F("mode="));    Serial.print(modeName());
    Serial.print(F(" Vbat="));   Serial.print(readBatteryVoltage(), 2);
    Serial.print(F(" Ifld="));   Serial.print(readFieldCurrent(), 2);
    Serial.print(F(" T="));      Serial.print(tempC(), 1);
    Serial.print(F("C Vset="));  Serial.print(targetVoltage(tempC()), 2);
    Serial.print(F(" duty="));   Serial.print(pwm_duty);
    Serial.print(F(" integ=")); Serial.print(integ, 2);
    Serial.print(F(" Kp="));     Serial.print(KP, 2);
    Serial.print(F(" Ki="));     Serial.println(KI, 2);
}

static void handleCommand(char* line) {
    while (*line == ' ') line++;
    if (*line == 0) return;

    char c = line[0];
    char* arg = line + 1;
    while (*arg == ' ') arg++;

    switch (c) {
        case 'h': case '?':
            printHelp();
            break;
        case 's':
            printStatus();
            break;
        case 'a':
            mode = MODE_AUTO;
            integ = 0.0f;
            Serial.println(F("AUTO"));
            break;
        case 'x':
            mode = MODE_DISABLED;
            Serial.println(F("DISABLED"));
            break;
        case 'd': {
            int d = atoi(arg);
            if (d < 0) d = 0; if (d > 100) d = 100;
            manual_duty = (uint8_t)d;
            mode = MODE_MANUAL;
            Serial.print(F("MANUAL duty="));
            Serial.println(d);
            break;
        }
        case 'v': {
            float v = atof(arg);
            vset_override = (v > 0.0f) ? v : 0.0f;
            Serial.print(F("Vset override="));
            Serial.println(vset_override, 2);
            break;
        }
        case 'g':
            Serial.print(F("Kp=")); Serial.print(KP, 3);
            Serial.print(F(" Ki=")); Serial.println(KI, 3);
            break;
        case 'i':
            integ = 0.0f;
            Serial.println(F("integ cleared"));
            break;
        case 'm': {
            int p = atoi(arg);
            telem_period_ms = (p < 0) ? 0 : (uint16_t)p;
            Serial.print(F("telem=")); Serial.println(telem_period_ms);
            break;
        }
        case 'f':
            fast_log = !fast_log;
            if (fast_log) Serial.println(F("# fastlog ON: t_ms,vbat,ifld,duty"));
            else          Serial.println(F("# fastlog OFF"));
            break;
        case 'k':
            if (line[1] == 'p') { KP = atof(arg+1); Serial.print(F("Kp=")); Serial.println(KP, 3); }
            else if (line[1] == 'i') { KI = atof(arg+1); Serial.print(F("Ki=")); Serial.println(KI, 3); }
            else Serial.println(F("?"));
            break;
        default:
            Serial.println(F("? (h for help)"));
            break;
    }
}

static void serialTask() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            cmd_buf[cmd_len] = 0;
            handleCommand(cmd_buf);
            cmd_len = 0;
        } else if (cmd_len < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_len++] = c;
        } else {
            cmd_len = 0;   // overflow, drop line
        }
    }
}

// =============================================================
void setup() {
    pinMode(RX_LED, OUTPUT);
    pinMode(TX_LED, OUTPUT);
    digitalWrite(RX_LED, LOW);
    digitalWrite(TX_LED, LOW);

    pinMode(BATTERY_V_IN,     INPUT);
    pinMode(FIELD_CURRENT_IN, INPUT);
    pinMode(TEMPSENSE_IN,     INPUT);
    pinMode(WARN_LED_CTL,     OUTPUT);
    digitalWrite(WARN_LED_CTL, HIGH);   // assume engine not running until proven otherwise

    pinMode(FIELDCOIL_CTL, OUTPUT);
    digitalWrite(FIELDCOIL_CTL, LOW);

    analogReference(DEFAULT);   // 5V (VCC from AP7370-50)
    Serial.begin(115200);

    pwmInit();

    Serial.println(F("Regulator ready. 'h' for help."));
}

void loop() {
    uint32_t now = millis();
    serialTask();
    temperatureTask(now);
    controlTask(now);
}
