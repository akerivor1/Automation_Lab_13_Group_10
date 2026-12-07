#include <Encoder.h>
#include <math.h>

#define ENCODER_A 2
#define ENCODER_B 3
#define MOTOR_CW 11
#define MOTOR_CCW 10
#define enA 9

Encoder myEnc(ENCODER_B, ENCODER_A);

float Kp = 0, Ki = 0, Kd = 0;
float desired_angle = 0;
float angle_deg = 0;

float error = 0;
float previous_error = 0;
float integral = 0;
float derivative = 0;
float control_signal = 0;

unsigned long previous_time = 0;
unsigned long start_time = 0;
unsigned long print_time = 0;

bool running = false;
bool zeroed = false;

const float max_power = 30.0;

// Convert encoder ticks to degrees
float tick_to_deg(long tick)
{
    return tick * 360.0 / 440.0;
}

// Motor direction
void forward()
{
    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);
}

void reverse()
{
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, HIGH);
}

// Stop motor
void stop_motor()
{
    analogWrite(enA, 0);
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, LOW);
}

// Motor control
void drive_motor(float power)
{
    power = constrain(power, -max_power, max_power);

    analogWrite(enA, 0);

    if (power > 0)
        forward();
    else if (power < 0)
        reverse();
    else
    {
        stop_motor();
        return;
    }

    int pwm = abs(power) * 255.0 / 100.0;
    analogWrite(enA, pwm);
}

// Get user input
void get_user_input()
{
    running = false;
    stop_motor();

    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input == "stop")
        return;

    if (input == "zero")
    {
        myEnc.write(0);
        zeroed = true;
        Serial.println("Encoder zeroed");
        return;
    }

    float values[4];
    char *end;
    const char *p = input.c_str();

    values[0] = strtod(p, &end);
    if (end == p || !isfinite(values[0]))
        return;
    p = end;

    values[1] = strtod(p, &end);
    if (end == p || !isfinite(values[1]))
        return;
    p = end;

    values[2] = strtod(p, &end);
    if (end == p || !isfinite(values[2]))
        return;
    p = end;

    values[3] = strtod(p, &end);
    if (end == p || !isfinite(values[3]))
        return;
    p = end;

    if (*p != '\0')
        return;

    Kp = values[0];
    Ki = values[1];
    Kd = values[2];
    desired_angle = values[3];

    if (Kp <= 0 || Ki < 0 || Kd < 0 ||
        desired_angle < -15 || desired_angle > 15)
    {
        Serial.println("Invalid parameters");
        return;
    }

    angle_deg = tick_to_deg(myEnc.read());

    if (!zeroed || abs(angle_deg) > 45)
    {
        Serial.println("Check initial angle and zero");
        return;
    }

    integral = 0;
    previous_error = desired_angle - angle_deg;

    start_time = millis();
    previous_time = start_time;
    print_time = start_time;

    running = true;

    Serial.print("0,");
    Serial.println(angle_deg, 2);
}

void setup()
{
    Serial.begin(9600);

    pinMode(enA, OUTPUT);
    pinMode(MOTOR_CW, OUTPUT);
    pinMode(MOTOR_CCW, OUTPUT);

    stop_motor();

    Serial.println("Enter zero");
    Serial.println("Enter Kp Ki Kd Target");
}

void loop()
{
    if (Serial.available() > 0)
        get_user_input();

    if (!running)
        return;

    unsigned long current_time = millis();

    if (current_time - previous_time < 10)
        return;

    float dt = (current_time - previous_time) / 1000.0;
    previous_time = current_time;

    // Read measured angle
    angle_deg = tick_to_deg(myEnc.read());

    // Safety limits
    if (abs(angle_deg) > 50 ||
        current_time - start_time >= 10000)
    {
        stop_motor();
        running = false;
        return;
    }

    // Calculate PID
    error = desired_angle - angle_deg;

    derivative = (error - previous_error) / dt;

    float new_integral = integral + error * dt;

    float u = Kp * error
              + Ki * new_integral
              + Kd * derivative;

    // Prevent integral windup
    if (abs(u) <= max_power ||
        (u > max_power && error < 0) ||
        (u < -max_power && error > 0))
    {
        integral = new_integral;
    }

    control_signal = Kp * error
                   + Ki * integral
                   + Kd * derivative;

    drive_motor(control_signal);

    previous_error = error;

    // Output time and angle every 20 ms
    if (current_time - print_time >= 20)
    {
        print_time = current_time;

        Serial.print(current_time - start_time);
        Serial.print(",");
        Serial.println(angle_deg, 2);
    }
}
