/*
 * motor_controller.ino — Arduino Nano
 * ====================================
 * Contrôle PID de 2 moteurs JGA370 12V 915RPM via L298N
 * Encodeurs 11 PPR × réduction 34:1 = 374 CPR effectif
 * Rayon roue 62.5 mm — séparation 380 mm
 *
 * Protocole Serial (9600 baud) :
 *   RPi → Arduino : L:0.300,R:0.300\n     (vitesses m/s)
 *   Arduino → RPi : ODOM:lv=0.299,rv=0.301,lt=1234,rt=1235\n
 *
 * Fréquence PID : 50 Hz (20 ms)
 * Timeout commande : 500 ms → arrêt moteurs
 */

// ═══════════════════════════════════════════════════════════════════
// PINOUT L298N
// ═══════════════════════════════════════════════════════════════════
#define ENA_PIN   5   // PWM moteur gauche
#define IN1_PIN   6   // Direction gauche A
#define IN2_PIN   7   // Direction gauche B
#define ENB_PIN  11   // PWM moteur droit
#define IN3_PIN   8   // Direction droit A
#define IN4_PIN   9   // Direction droit B

// ═══════════════════════════════════════════════════════════════════
// ENCODEURS (interruptions)
// ═══════════════════════════════════════════════════════════════════
#define ENC_L_A   2   // INT0 — encodeur gauche canal A
#define ENC_L_B   4   // encodeur gauche canal B (sens)
#define ENC_R_A   3   // INT1 — encodeur droit canal A
#define ENC_R_B  12   // encodeur droit canal B (sens)

// ═══════════════════════════════════════════════════════════════════
// CONSTANTES ROBOT
// ═══════════════════════════════════════════════════════════════════
const int    PPR_MOTOR       = 11;        // Impulsions par tour moteur
const float  GEAR_RATIO      = 34.0;      // Réduction JGA370
const float  CPR             = PPR_MOTOR * GEAR_RATIO;  // = 374 ticks/tour roue
const float  WHEEL_RADIUS    = 0.0625;    // mètres
const float  WHEEL_CIRC      = 2.0 * PI * WHEEL_RADIUS; // ~0.3927 m
const float  TICKS_PER_METER = CPR / WHEEL_CIRC;        // ~952 ticks/m

// ═══════════════════════════════════════════════════════════════════
// PID
// ═══════════════════════════════════════════════════════════════════
const float KP = 1.0;  // Réduit pour éviter les oscillations
const float KI = 5.0;  // Intégral pour compenser l'erreur stationnaire
const float KD = 0.0;  // DOIT ÊTRE 0 (le bruit de quantification à 50Hz rend le D instable)
const float K_FF = 1.0; // Feedforward (1.0 = 100% de la PWM théorique)

const unsigned long PID_INTERVAL_MS   = 20;   // 50 Hz
const unsigned long ODOM_INTERVAL_MS  = 50;   // 20 Hz
const unsigned long CMD_TIMEOUT_MS    = 500;  // 500 ms : Sécurité vitale pour la production avec ROS 2

// ═══════════════════════════════════════════════════════════════════
// VARIABLES GLOBALES
// ═══════════════════════════════════════════════════════════════════

// Encodeurs (volatile car ISR)
volatile long enc_left_ticks  = 0;
volatile long enc_right_ticks = 0;

// Vitesses cibles (m/s) — reçues via Serial
float target_vel_left  = 0.0;
float target_vel_right = 0.0;

// Vitesses actuelles (m/s) — calculées depuis encodeurs
float current_vel_left  = 0.0;
float current_vel_right = 0.0;

// PID état
float pid_integral_left  = 0.0;
float pid_integral_right = 0.0;
float pid_prev_error_left  = 0.0;
float pid_prev_error_right = 0.0;

// Ticks précédents (pour calcul vitesse)
long prev_ticks_left  = 0;
long prev_ticks_right = 0;

// Timing
unsigned long last_pid_time  = 0;
unsigned long last_odom_time = 0;
unsigned long last_cmd_time  = 0;

// Buffer Serial
String serial_buffer = "";

// ═══════════════════════════════════════════════════════════════════
// ISR — Interruptions encodeurs
// ═══════════════════════════════════════════════════════════════════

void isrLeftEncoder() {
    if (digitalRead(ENC_L_B) == HIGH) {
        enc_left_ticks++;
    } else {
        enc_left_ticks--;
    }
}

void isrRightEncoder() {
    if (digitalRead(ENC_R_B) == HIGH) {
        enc_right_ticks++;
    } else {
        enc_right_ticks--;
    }
}

// ═══════════════════════════════════════════════════════════════════
// MOTEUR — Commande PWM + direction
// ═══════════════════════════════════════════════════════════════════

void setMotorLeft(int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm >= 0) {
        digitalWrite(IN1_PIN, HIGH);
        digitalWrite(IN2_PIN, LOW);
        analogWrite(ENA_PIN, pwm);
    } else {
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, HIGH);
        analogWrite(ENA_PIN, -pwm);
    }
}

void setMotorRight(int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm >= 0) {
        digitalWrite(IN3_PIN, HIGH);
        digitalWrite(IN4_PIN, LOW);
        analogWrite(ENB_PIN, pwm);
    } else {
        digitalWrite(IN3_PIN, LOW);
        digitalWrite(IN4_PIN, HIGH);
        analogWrite(ENB_PIN, -pwm);
    }
}

void stopMotors() {
    analogWrite(ENA_PIN, 0);
    analogWrite(ENB_PIN, 0);
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
}

// ═══════════════════════════════════════════════════════════════════
// PID — Mise à jour
// ═══════════════════════════════════════════════════════════════════

void updatePID() {
    // Lire ticks courants (copie atomique)
    noInterrupts();
    long ticks_l = enc_left_ticks;
    long ticks_r = enc_right_ticks;
    interrupts();

    // Calculer vitesse (m/s)
    float dt = PID_INTERVAL_MS / 1000.0;
    long delta_l = ticks_l - prev_ticks_left;
    long delta_r = ticks_r - prev_ticks_right;
    prev_ticks_left  = ticks_l;
    prev_ticks_right = ticks_r;

    // Lissage de la vitesse actuelle (Filtre passe-bas) pour réduire le bruit de quantification
    current_vel_left  = 0.3 * ((delta_l / CPR) * WHEEL_CIRC / dt) + 0.7 * current_vel_left;
    current_vel_right = 0.3 * ((delta_r / CPR) * WHEEL_CIRC / dt) + 0.7 * current_vel_right;

    // ── PID moteur gauche ────────────────────────────────────────
    if (abs(target_vel_left) < 0.01) {
        pid_integral_left = 0;
        setMotorLeft(0);
    } else {
        float error_l = target_vel_left - current_vel_left;
        pid_integral_left += error_l * dt;
        pid_integral_left = constrain(pid_integral_left, -0.6, 0.6); // Limite l'anti-windup
        
        // Output en m/s
        float output_l = (K_FF * target_vel_left) + (KP * error_l) + (KI * pid_integral_left);
        int pwm_l = (int)(output_l * 255.0 / 0.6); // 0.6 m/s = max speed approx
        setMotorLeft(pwm_l);
    }

    // ── PID moteur droit ─────────────────────────────────────────
    if (abs(target_vel_right) < 0.01) {
        pid_integral_right = 0;
        setMotorRight(0);
    } else {
        float error_r = target_vel_right - current_vel_right;
        pid_integral_right += error_r * dt;
        pid_integral_right = constrain(pid_integral_right, -0.6, 0.6);
        
        // Output en m/s
        float output_r = (K_FF * target_vel_right) + (KP * error_r) + (KI * pid_integral_right);
        int pwm_r = (int)(output_r * 255.0 / 0.6);
        setMotorRight(pwm_r);
    }
}

// ═══════════════════════════════════════════════════════════════════
// SERIAL — Lecture commandes
// ═══════════════════════════════════════════════════════════════════

void readSerial() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            parseCommand(serial_buffer);
            serial_buffer = "";
        } else {
            serial_buffer += c;
        }
    }
}

void parseCommand(String cmd) {
    cmd.trim();
    int l_idx = cmd.indexOf("L:");
    int r_idx = cmd.indexOf("R:");

    bool updated = false;

    if (l_idx >= 0) {
        int end_l = cmd.indexOf(',', l_idx);
        if (end_l == -1) end_l = cmd.length();
        target_vel_left = cmd.substring(l_idx + 2, end_l).toFloat();
        updated = true;
    }

    if (r_idx >= 0) {
        int end_r = cmd.indexOf(',', r_idx);
        if (end_r == -1) end_r = cmd.length();
        target_vel_right = cmd.substring(r_idx + 2, end_r).toFloat();
        updated = true;
    }

    if (updated) {
        last_cmd_time = millis();
    }
}

// ═══════════════════════════════════════════════════════════════════
// ODOM — Publication via Serial
// ═══════════════════════════════════════════════════════════════════

void publishOdom() {
    noInterrupts();
    long tl = enc_left_ticks;
    long tr = enc_right_ticks;
    interrupts();

    Serial.print("ODOM:lv=");
    Serial.print(current_vel_left, 4);
    Serial.print(",rv=");
    Serial.print(current_vel_right, 4);
    Serial.print(",lt=");
    Serial.print(tl);
    Serial.print(",rt=");
    Serial.println(tr);
}

// ═══════════════════════════════════════════════════════════════════
// SETUP
// ═══════════════════════════════════════════════════════════════════

void setup() {
    Serial.begin(9600);

    // Pins moteurs
    pinMode(ENA_PIN, OUTPUT);
    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(ENB_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);

    // Pins encodeurs
    pinMode(ENC_L_A, INPUT_PULLUP);
    pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);

    // Interruptions
    attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeftEncoder, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRightEncoder, RISING);

    // Arrêt initial
    stopMotors();

    last_pid_time  = millis();
    last_odom_time = millis();
    last_cmd_time  = millis();

    Serial.println("STEREO_ROVER_MOTOR_READY");
}

// ═══════════════════════════════════════════════════════════════════
// LOOP
// ═══════════════════════════════════════════════════════════════════

void loop() {
    unsigned long now = millis();

    // Lire commandes Serial
    readSerial();

    // Timeout sécurité
    if (now - last_cmd_time > CMD_TIMEOUT_MS) {
        target_vel_left  = 0.0;
        target_vel_right = 0.0;
        pid_integral_left  = 0.0;
        pid_integral_right = 0.0;
    }

    // PID à 50 Hz
    if (now - last_pid_time >= PID_INTERVAL_MS) {
        last_pid_time = now;
        updatePID();
    }

    // Publication odom à 20 Hz
    if (now - last_odom_time >= ODOM_INTERVAL_MS) {
        last_odom_time = now;
        publishOdom();
    }
}
