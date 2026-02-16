#include "PID.h"
#include <arduino.h>
// switch parts
int switch_pwm_A = 0;
int switch_pwm_B = 0;
bool usePIDCompute = false;
float spd_rate_A = 1.0;
float spd_rate_B = 1.0;
bool heartbeatStopFlag = false;
extern PIDController pidZ;
float MAX_ANGULAR_RATE = 3; 
float SMC_GAIN = 0.6; 
float SMC_BOUNDARY = 1.3; 
float MIN_PWM_MOVES = 90.0;
float MIN_PWM_LINEAR = 10.0;   // Deadband for Linear Motion
float LINEAR_SLOPE   = 410.0;  // Calibrated from your 0.1 m/s test

// NEW PARAMETER: LAMBDA
// Controls how fast the steady-state error is eliminated.
// Start with 2.0. If it fixes the error too slowly, increase to 4.0 or 5.0.
float LAMBDA = 8.0; 

// STATIC VARIABLES FOR INTEGRATION
static float integral_error = 0.0;
static unsigned long last_time_micros = 0;

struct ISMC_Config {
    float lambda;       // Bandwidth (Response speed)
    float alpha;        // Power Rate (0.6-0.9 reduces chattering)
    float K_sw;         // Switching Gain (Robustness)
    float K_damp;       // Damping Gain (Stability)
    float boundary;     // Boundary layer (Smoothness)
    float deadzone_norm; // Normalized Friction Feedforward (0.0 to 1.0)
};

struct ISMC_State {
    float integral_error;
    bool is_initialized;
    unsigned long last_time_us;
};

// --- Global Instantiation ---

// 1. Angular Controller (Needs HIGH friction comp ~90 PWM)
ISMC_Config config_ang = {
   .lambda   = 4.0,   
   .alpha    = 0.75,  
   .K_sw     = 8.0,    // High gain to force turning
   .K_damp   = 1.5,
   .boundary = 0.2,
   .deadzone_norm = 0.35 // ~90 PWM out of 255
};
ISMC_State state_ang = {0.0, false, 0};

// 2. Linear Controller (Needs LOW friction comp ~20 PWM)
ISMC_Config config_lin = {
   .lambda   = 2.0,
   .alpha    = 0.90,   // Higher alpha = smoother acceleration
   .K_sw     = 3.0,    // Lower gain for gentle movements
   .K_damp   = 1.0,
   .boundary = 0.1,
   .deadzone_norm = 0.08 // ~20 PWM out of 255
};
ISMC_State state_lin = {0.0, false, 0};




void movtionPinInit(){
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  ledcSetup(channel_A, freq, ANALOG_WRITE_BITS);
  ledcAttachPin(PWMA, channel_A);

  ledcSetup(channel_B, freq, ANALOG_WRITE_BITS);
  ledcAttachPin(PWMB, channel_B);

  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}


void switchEmergencyStop(){
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);

  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}


void switchPortCtrlA(float pwmInputA){
  int pwmIntA = round(pwmInputA * spd_rate_A);
  if(abs(pwmIntA) < 1e-6){
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    return;
  }

  if(pwmIntA > 0){
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    ledcWrite(channel_A, pwmIntA);
  }
  else{
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    ledcWrite(channel_A,-pwmIntA);
  }
}


void switchPortCtrlB(float pwmInputB){
  int pwmIntB = round(pwmInputB * spd_rate_B);
  if(abs(pwmIntB) < 1e-6){
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    return;
  }

  if(pwmIntB > 0){
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    ledcWrite(channel_B, pwmIntB);
  }
  else{
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    ledcWrite(channel_B,-pwmIntB);
  }
}


void switchCtrl(int pwmIntA, int pwmIntB) {
    switch_pwm_A = pwmIntA;
    switch_pwm_B = pwmIntB;
    switchPortCtrlA(switch_pwm_A);
    switchPortCtrlB(switch_pwm_B);
}


void lightCtrl(int pwmIn) {
  switch_pwm_A = pwmIn;
  switchPortCtrlA(-abs(switch_pwm_A));
}


void setSpdRate(float inputL, float inputR) {
  inputL = abs(inputL);
  if (inputL > 1) {
    inputL = 1;
  }
  inputR = abs(inputR);
  if (inputR > 1) {
    inputR = 1;
  }
  spd_rate_A = inputL;
  spd_rate_B = inputR;
}


void getSpdRate() {
  jsonInfoHttp.clear();
  jsonInfoHttp["T"] = CMD_GET_SPD_RATE;

  jsonInfoHttp["L"] = spd_rate_A;
  jsonInfoHttp["R"] = spd_rate_B;

  String getInfoJsonString;
  serializeJson(jsonInfoHttp, getInfoJsonString);
  Serial.println(getInfoJsonString);
}



// movtion parts.
// A-left, B-right

ESP32Encoder encoderA;
ESP32Encoder encoderB;

static unsigned long lastTime = 0;
static unsigned long lastLeftSpdTime = 0;
static unsigned long lastRightSpdTime = 0;
int lastEncoderA = 0;
int lastEncoderB = 0;

double speedGetA;
double speedGetB;

double plusesRate = 3.14159265359 * WHEEL_D / ONE_CIRCLE_PLUSES;


void initEncoders() {
  // if(SET_MOTOR_DIR){
  //   encoderA.attachHalfQuad(AENCB, AENCA);
  //   encoderB.attachHalfQuad(BENCB, BENCA);
  // }else{
  encoderA.attachHalfQuad(AENCA, AENCB);
  encoderB.attachHalfQuad(BENCA, BENCB);
  // }
  encoderA.setCount(0);
  encoderB.setCount(0);
}

void getWheelSpeed() {
  unsigned long currentTime = micros();
  long encoderPulsesA = encoderA.getCount();
  long encoderPulsesB = encoderB.getCount();

  if (!SET_MOTOR_DIR) {
    speedGetA = (plusesRate * (encoderPulsesA - lastEncoderA)) / ((double)(currentTime - lastTime) / 1000000);
    speedGetB = (plusesRate * (encoderPulsesB - lastEncoderB)) / ((double)(currentTime - lastTime) / 1000000);
  } else {
    speedGetA = (plusesRate * (lastEncoderA - encoderPulsesA)) / ((double)(currentTime - lastTime) / 1000000);
    speedGetB = (plusesRate * (lastEncoderB - encoderPulsesB)) / ((double)(currentTime - lastTime) / 1000000);
  }
  lastEncoderA = encoderPulsesA;
  lastEncoderB = encoderPulsesB;
  lastTime = currentTime;
}

void getLeftSpeed() {
  unsigned long currentTime = micros();
  long encoderPulsesA = encoderA.getCount();
  if (!SET_MOTOR_DIR) {
    speedGetA = (plusesRate * (encoderPulsesA - lastEncoderA)) / ((double)(currentTime - lastLeftSpdTime) / 1000000);
  } else {
    speedGetA = (plusesRate * (lastEncoderA - encoderPulsesA)) / ((double)(currentTime - lastLeftSpdTime) / 1000000);
  }
  lastEncoderA = encoderPulsesA;
  lastLeftSpdTime = currentTime;
}

void getRightSpeed() {
  unsigned long currentTime = micros();
  long encoderPulsesB = encoderB.getCount();
  if (!SET_MOTOR_DIR) {
    speedGetB = (plusesRate * (encoderPulsesB - lastEncoderB)) / ((double)(currentTime - lastRightSpdTime) / 1000000);
  } else {
    speedGetB = (plusesRate * (lastEncoderB - encoderPulsesB)) / ((double)(currentTime - lastRightSpdTime) / 1000000);
  }
  lastEncoderB = encoderPulsesB;
  lastRightSpdTime = currentTime;
}





// --- PID Controller ---

PID_v2 pidA(__kp, __ki, __kd, PID::Direct);
PID_v2 pidB(__kp, __ki, __kd, PID::Direct);

double outputA = 0;
double outputB = 0;
double setpointA = 0;
double setpointB = 0;

int setpoint_interval = 200;
unsigned long setpoint_cmd_recv = millis();
unsigned long setpoint_last_time = millis();
float setpointA_buffer;
float setpointB_buffer;
float setpointA_last;
float setpointB_last;
float change_offset = 0.005;
bool new_setpoint_flag = false;

void pidControllerInit() {
  pidA.Start(speedGetA,
             outputA,
             setpointA);
  pidA.SetOutputLimits(-255, 255);
  pidA.SetMode(PID::Automatic);

  pidB.Start(speedGetB,
             outputB,
             setpointB);
  pidB.SetOutputLimits(-255, 255);
  pidB.SetMode(PID::Automatic);
}

void leftCtrl(float pwmInputA){
  int pwmIntA = round(pwmInputA);
  if (mainType != 3) {
    speedGetA = pwmIntA;
  }
  if(SET_MOTOR_DIR){
    if(pwmIntA < 0){
      digitalWrite(AIN1, HIGH);
      digitalWrite(AIN2, LOW);
      ledcWrite(channel_A, abs(pwmIntA));
    }
    else{
      digitalWrite(AIN1, LOW);
      digitalWrite(AIN2, HIGH);
      ledcWrite(channel_A, abs(pwmIntA));
    }
  }else{
    if(pwmIntA < 0){
      digitalWrite(AIN1, LOW);
      digitalWrite(AIN2, HIGH);
      ledcWrite(channel_A, abs(pwmIntA));
    }
    else{
      digitalWrite(AIN1, HIGH);
      digitalWrite(AIN2, LOW);
      ledcWrite(channel_A, abs(pwmIntA));
    }
  }
}

void rightCtrl(float pwmInputB){
  int pwmIntB = round(pwmInputB);
  if (mainType != 3) {
    speedGetB = pwmIntB;
  }
  if(SET_MOTOR_DIR){
    if(pwmIntB < 0){
      digitalWrite(BIN1, HIGH);
      digitalWrite(BIN2, LOW);
      ledcWrite(channel_B, abs(pwmIntB));
    }
    else{
      digitalWrite(BIN1, LOW);
      digitalWrite(BIN2, HIGH);
      ledcWrite(channel_B, abs(pwmIntB));
    }
  }else{
    if(pwmIntB < 0){
      digitalWrite(BIN1, LOW);
      digitalWrite(BIN2, HIGH);
      ledcWrite(channel_B, abs(pwmIntB));
    }
    else{
      digitalWrite(BIN1, HIGH);
      digitalWrite(BIN2, LOW);
      ledcWrite(channel_B, abs(pwmIntB));
    }
  }
}


float compensateFriction(float effort, float deadzone_norm) {
    // Deadband to prevent oscillation around exact zero
    if (abs(effort) < 0.001) return 0.0;

    // Add the static friction offset in the direction of motion
    // If effort is 0.01, result becomes 0.01 + 0.35 = 0.36
    float direction = (effort > 0)? 1.0 : -1.0;
    return effort + (direction * deadzone_norm);
}

float applyAngularFrictionComp(float effort, float linear_cmd) {
    if (abs(effort) < 0.001) return 0.0; 
    
    // --- THE FIX ---
    // CASE 1: MOVING LINEARLY
    // If the robot is moving (linear > 1%), the wheels are rolling.
    // We DO NOT need a minimum kick. We rely purely on the SMC.
    // This allows the SMC to output tiny corrections (e.g., PWM 5 or 10) 
    // without "Chattering" (jumping to 90).
    if (abs(linear_cmd) > 0.01) {
        // Pure linear scaling: 0.1 effort -> 25.5 PWM
        return effort * 255.0; 
    } 

    // CASE 2: STOPPED (PIVOT)
    // We are fighting Static Friction. We MUST kick it.
    // Maps 0.0 effort -> 90.0 PWM
    float min_pwm = MIN_PWM_MOVES;
    float output = min_pwm + (abs(effort) * (255.0 - min_pwm));
    
    // Restore direction
    if (effort < 0) output = -output;
    return output;
}


float compute_ISMC(float ref, float meas, float dt, ISMC_Config &cfg, ISMC_State &state) {
    // 1. Compute Error
    float error = ref - meas;

    // 2. ISMC Initialization (One-shot)
    // Ensures the system starts ON the sliding surface s=0
    if (!state.is_initialized) {
        state.integral_error = -error / cfg.lambda;
        state.is_initialized = true;
    }

    // 3. Update Integral Term (Trapezoidal integration)
    // Note: This is the integral of error used to form the SURFACE 's'
    state.integral_error += error * dt;

    // 4. Compute Sliding Surface 's'
    float s = error + cfg.lambda * state.integral_error;

    // 5. Power Rate Reaching Law
    // Term 1: Power term |s|^alpha * sgn(s)
    // Use saturation function for sgn(s) to reduce chattering
    float sign_term;
    if (s > cfg.boundary) sign_term = 1.0;
    else if (s < -cfg.boundary) sign_term = -1.0;
    else sign_term = s / cfg.boundary;

    float power_term = pow(abs(s), cfg.alpha) * sign_term;
    
    // Term 2: Linear Damping (Optional but recommended)
    float linear_term = s;

    // Total Switching Control Effort
    float u_sw = cfg.K_sw * power_term + cfg.K_damp * linear_term;

    // 6. Equivalent Control (Feedforward) approximation
    // If a model exists, u_eq = (1/b) * (dot_ref + a*v...). 
    // Without a model, we rely on u_sw or add a simple proportional term.
    float u_total = u_sw; 

    // 7. Output Saturation (Hardware Limits)
    if (u_total > 1.0) u_total = 1.0;
    if (u_total < -1.0) u_total = -1.0;

    return u_total;
}

float sat(float error, float boundary) {
    if (error > boundary) return 1.0;
    if (error < -boundary) return -1.0;
    return error / boundary;
}

void setGoalSpeed(float linear, float angular) {
    usePIDCompute = false;

    // 1. CALCULATE DT (Delta Time)
    // Precise integration requires knowing how much time passed since the last loop.
    unsigned long now = micros();
    float dt = (now - last_time_micros) / 1000000.0; // Convert micros to seconds
    last_time_micros = now;

    // Safety: If dt is too large (e.g. first run or lag), clamp it to avoid integral spikes.
    if (dt > 0.1 || dt < 0.0) dt = 0.0;
    // 2. HARD STOP & RESET
    // Crucial: Clear the "Memory" when the robot stops.
    if (abs(linear) < 0.001 && abs(angular) < 0.001) {
        integral_error = 0.0;
        leftCtrl(0);
        rightCtrl(0);
        return; 
    }

    // 3. CALCULATE ERROR
    float current_angular_rads = gz * 0.01745; 
    float error = angular - current_angular_rads;

    // 4. UPDATE INTEGRAL SURFACE (Riemann Sum)
    integral_error += error * dt;

    // ANTI-WINDUP: 
    // Prevent the integral from growing infinitely if the robot is physically stuck.
    // Clamping to +/- 0.5 allows it to add up to 50% extra effort, but no more.
    if (integral_error > 0.5) integral_error = 0.5;
    if (integral_error < -0.5) integral_error = -0.5;

    // 5. CALCULATE SLIDING SURFACE 's'
    // This is the Integral Sliding Surface equation.
    float s = error + (LAMBDA * integral_error);

    // 6. CONTROL LAW
    float u_eq = angular / MAX_ANGULAR_RATE;
    
    // Note: We saturate based on 's', not 'error'
    float u_sw = SMC_GAIN * sat(s, SMC_BOUNDARY); 
    
    float angular_effort = u_eq + u_sw; 

    // 7. FRICTION MAP & OUTPUT
    float angular_pwm = applyAngularFrictionComp(angular_effort, linear);
    float linear_pwm = 0.0;
    if (abs(linear) > 0.001) {
        float min_pwm_linear = 10.0;
        // Formula: min_offset + (remaining_range * command)
        linear_pwm = min_pwm_linear + (abs(linear) * (255.0 - min_pwm_linear));
        if (linear < 0) linear_pwm = -linear_pwm;
    }
    


    float left_total  = linear_pwm - angular_pwm;
    float right_total = linear_pwm + angular_pwm;

    if (left_total > 255.0) left_total = 255.0;
    if (left_total < -255.0) left_total = -255.0;
    if (right_total > 255.0) right_total = 255.0;
    if (right_total < -255.0) right_total = -255.0;

    leftCtrl(left_total * spd_rate_A);
    rightCtrl(right_total * spd_rate_B);
}

void pidControllerCompute() {
  if (!usePIDCompute) {
    return;
  }

  outputA = pidA.Run(speedGetA);
  if (abs(outputA)<THRESHOLD_PWM) {
    outputA = 0;
  }
  if (setpointA == 0 && speedGetA == 0) {
    outputA = 0;
  }
  leftCtrl(outputA);

  outputB = pidB.Run(speedGetB);
  if (abs(outputB)<THRESHOLD_PWM) {
    outputB = 0;
  }
  if (setpointB == 0 && speedGetB == 0) {
    outputB = 0;
  }
  rightCtrl(outputB);
}

void LeftPidControllerCompute() {
  if (!usePIDCompute) {
    return;
  }

  outputA = pidA.Run(speedGetA);
  if (abs(outputA)<THRESHOLD_PWM) {
    outputA = 0;
  }
  if (setpointA == 0 && speedGetA == 0) {
    outputA = 0;
  }
  leftCtrl(outputA);
}

void RightPidControllerCompute() {
  if (!usePIDCompute) {
    return;
  }

  outputB = pidB.Run(speedGetB);
  if (abs(outputB)<THRESHOLD_PWM) {
    outputB = 0;
  }
  if (setpointB == 0 && speedGetB == 0) {
    outputB = 0;
  }
  rightCtrl(outputB);
}

void setPID(float inputP, float inputI, float inputD, float inputLimits) {
  __kp = inputP;
  __ki = inputI;
  __kd = inputD;
  windup_limits = inputLimits;
  pidA.SetTunings(__kp, __ki, __kd);
  pidB.SetTunings(__kp, __ki, __kd);
}

void rosCtrl(float rosX, float rosZ) {
  setpointA = rosX - (rosZ * TRACK_WIDTH / 2.0);
  setpointB = rosX + (rosZ * TRACK_WIDTH / 2.0);
  setGoalSpeed(setpointA, setpointB);
}

void heartBeatCtrl() {
  if (currentTimeMillis - lastCmdRecvTime > 1000 /*HEART_BEAT_DELAY*/) {
    if (!heartbeatStopFlag) {
      heartbeatStopFlag = true;
      setGoalSpeed(0, 0);
      // leftCtrl(0);
      // rightCtrl(0);
    }
  }
}

void changeHeartBeatDelay(int inputCmd) {
  HEART_BEAT_DELAY = inputCmd;
}

void mm_settings(byte inputMain, byte inputModule) {
  mainType = inputMain;
  moduleType = inputModule;

  if (mainType == 1) {
    WHEEL_D = 0.0800;
    ONE_CIRCLE_PLUSES = 2100;
    TRACK_WIDTH = 0.125;
    SET_MOTOR_DIR = false; // checked
    usePIDCompute = false;
  } else if (mainType == 2) {
    WHEEL_D = 0.0800;
    ONE_CIRCLE_PLUSES = 1650;
    TRACK_WIDTH = 0.172;
    SET_MOTOR_DIR = true; // checked
    usePIDCompute = false;
  } else if (mainType == 3) {
    WHEEL_D = 0.0523;
    ONE_CIRCLE_PLUSES = 1092;
    TRACK_WIDTH = 0.141;
    SET_MOTOR_DIR = true; // checked
    usePIDCompute = true;
  }
  plusesRate = 3.14159265359 * WHEEL_D / ONE_CIRCLE_PLUSES;
  // initEncoders();

  if (mainType == 1) {
    screenLine_2 = "RaspRover";
  } else if (mainType == 2) {
    screenLine_2 = "UGV02";
  } else if (mainType == 3) {
    screenLine_2 = "UGV01";
  } 

  if (moduleType == 0) {
    screenLine_2 += " Null";
  } else if (moduleType == 1) {
    screenLine_2 += " Arm";
  } else if (moduleType == 2) {
    screenLine_2 += " PT";
  } 
}