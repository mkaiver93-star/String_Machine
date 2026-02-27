/*
 * PROJECT: Keypad-Controlled Revolution Counter Motor Controller
 * CONTROLLER: Teensy 4.0
 * MOTOR DRIVER: TB67H420FTG
 * MOTOR: 37D 12V 6.3:1 Gearmotor w/ 64 CPR Encoder
 * INPUT: VK36N16I Capacitive I2C Keypad (16 keys)
 * OUTPUT: 20x4 I2C LCD Display (2004A)
 * 
 * Description: Closed-loop revolution controller with bidirectional motion,
 * soft ramping, jog control, and encoder feedback.
 */

#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <EEPROM.h>  // For saving settings

// ============================================================
// HARDWARE PIN DEFINITIONS
// ============================================================

// Motor Driver Pins (TB67H420FTG)
#define PIN_INA1  7   // Direction control 1
#define PIN_INA2  8   // Direction control 2
#define PIN_PWMA  9   // PWM speed control (Teensy 4.0 - all pins support PWM)

// Encoder Pins (Teensy 4.0 - all digital pins support interrupts)
#define PIN_ENC_A 2   // Yellow wire - Encoder Channel A
#define PIN_ENC_B 3   // White wire - Encoder Channel B

// I2C Devices (share same SDA/SCL bus - pins 18/19)
// LCD I2C Address: 0x27 (or 0x3F)
// VK36N16I Keypad I2C Address: 0x65

// ============================================================
// VK36N16I CAPACITIVE KEYPAD CONFIGURATION
// ============================================================

#define KEYPAD_I2C_ADDR 0x65  // VK36N16I I2C address

// Key mapping: bit position to key character
// Based on VK36N16I hardware mapping
const char keyMap[16] = {
  '1',  // bit 0
  '4',  // bit 1
  '7',  // bit 2
  '*',  // bit 3
  '2',  // bit 4
  '5',  // bit 5
  '8',  // bit 6
  '0',  // bit 7
  '3',  // bit 8
  '6',  // bit 9
  '9',  // bit 10
  '#',  // bit 11
  'A',  // bit 12
  'B',  // bit 13
  'C',  // bit 14
  'D'   // bit 15
};

// Keypad state tracking
uint16_t lastKeyState = 0;
unsigned long lastKeypadRead = 0;
const unsigned long KEYPAD_READ_INTERVAL = 50; // Read keypad every 50ms

// ============================================================
// ENCODER CONFIGURATION
// ============================================================

const float ENCODER_CPR = 64.0;      // Counts per revolution (motor shaft)
const float GEAR_RATIO = 6.3;        // Gear reduction
// TUNABLE: Adjust this if display doesn't match actual revolutions
// Currently set to 403.2 (64 × 6.3) - was 1612.8 but showing 0.25 per actual rev
float COUNTS_PER_REV = 403.2;

volatile long encoderCount = 0;      // Current encoder position

// ============================================================
// STATE MACHINE
// ============================================================

enum State {
  ST_IDLE,
  ST_RUNNING_TO_TARGET,
  ST_RUNNING_CONTINUOUS,
  ST_STOPPED,
  ST_JOG_FORWARD,
  ST_JOG_BACKWARD,
  ST_SETTINGS_MENU        // Settings configuration menu
};

State currentState = ST_IDLE;

// ============================================================
// SETTINGS MENU SYSTEM
// ============================================================

// EEPROM settings
#define EEPROM_MAGIC 0x52C1  // Magic number to verify valid EEPROM data
#define EEPROM_VERSION 1     // Settings version
#define EEPROM_START_ADDR 0  // Start address in EEPROM

// Menu navigation
int currentMenuItem = 0;
const int MENU_ITEMS = 12;  // Increased to include COUNTS_PER_REV and SAVE/RESET options
bool inEditMode = false;

// Menu item names
const char* menuItems[] = {
  "RUN SPEED",
  "SLOW SPEED", 
  "CRAWL SPEED",
  "JOG SPEED",
  "RAMP STEP",
  "SLOW ZONE",
  "CRAWL ZONE",
  "STOP TOL",
  "RESTART TOL",
  "COUNTS/REV",     // NEW: Encoder calibration
  "SAVE SETTINGS",  // NEW: Save to EEPROM
  "EXIT MENU"
};

// ============================================================
// MOTION CONTROL VARIABLES
// ============================================================

long targetRevolutions = 0;          // User-entered target (revolutions)
long targetCounts = 0;               // Target in encoder counts
long startPosition = 0;              // Position when motion started
bool isNegative = false;             // Direction flag for input
bool lastMotorDirection = true;      // Track last motor direction (true=forward, false=reverse)

String inputBuffer = "";             // Keypad input buffer
unsigned long lastClearPress = 0;    // For double-press detection
bool clearPressed = false;

// ============================================================
// RAMP CONTROL SYSTEM (Tunable via Settings Menu)
// ============================================================

int currentPWM = 0;                  // Current PWM value
int targetPWM = 0;                   // Desired PWM value
const int MAX_PWM = 255;             // Maximum PWM (fixed)

// Tunable speed settings
int JOG_SPEED = 180;           // Jog PWM speed
int RUN_SPEED = 220;           // Full run speed
int SLOW_SPEED = 80;           // Speed when approaching target
int CRAWL_SPEED = 50;          // Very slow speed for final approach
int RAMP_STEP = 6;             // PWM change per ramp update
unsigned long RAMP_INTERVAL = 20; // Ramp update interval (ms) - fixed
unsigned long lastRampUpdate = 0;

// Tunable deceleration zones (in encoder counts)
long SLOW_ZONE = 3200;         // Start slowing before target (~2 revs)
long CRAWL_ZONE = 800;         // Crawl before target (~0.5 rev)
long STOP_TOLERANCE = 100;     // Accept position within ±100 counts
long RESTART_TOLERANCE = 200;  // Only restart if error > 200 counts

// ============================================================
// DISPLAY SYSTEM
// ============================================================

// I2C LCD 2004A (20x4 characters) using hd44780 library
// Auto-detects I2C address (usually 0x27 or 0x3F)
// This library is more reliable than LiquidCrystal_I2C
hd44780_I2Cexp lcd;  // Auto-detect LCD on I2C bus
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 100; // Update display every 100ms

// ============================================================
// ENCODER INTERRUPT SERVICE ROUTINES
// ============================================================

void encoderISR_A() {
  // Read both encoder pins
  bool A = digitalRead(PIN_ENC_A);
  bool B = digitalRead(PIN_ENC_B);
  
  // Determine direction using quadrature logic
  // INVERTED: Swap increment/decrement to fix reversed encoder
  if (A == B) {
    encoderCount--;  // Was ++
  } else {
    encoderCount++;  // Was --
  }
}

void encoderISR_B() {
  // Read both encoder pins
  bool A = digitalRead(PIN_ENC_A);
  bool B = digitalRead(PIN_ENC_B);
  
  // Determine direction using quadrature logic
  // INVERTED: Swap increment/decrement to fix reversed encoder
  if (A != B) {
    encoderCount--;  // Was ++
  } else {
    encoderCount++;  // Was --
  }
}

// ============================================================
// VK36N16I KEYPAD FUNCTIONS
// ============================================================

// Read 16-bit key state from VK36N16I
uint16_t readKeypadState() {
  Wire.beginTransmission(KEYPAD_I2C_ADDR);
  Wire.endTransmission();
  
  // Request 2 bytes (16 bits) from VK36N16I
  Wire.requestFrom(KEYPAD_I2C_ADDR, 2);
  
  if (Wire.available() >= 2) {
    uint8_t lowByte = Wire.read();   // Read low byte
    uint8_t highByte = Wire.read();  // Read high byte
    
    // Combine into 16-bit value
    uint16_t keyState = (highByte << 8) | lowByte;
    return keyState;
  }
  
  return 0; // No keys pressed or error
}

// Get the currently pressed key (returns '\0' if none or multiple)
char getKeyPressed() {
  if (millis() - lastKeypadRead < KEYPAD_READ_INTERVAL) {
    return '\0'; // Don't read too frequently
  }
  
  lastKeypadRead = millis();
  uint16_t currentKeyState = readKeypadState();
  
  // Detect key press (transition from not pressed to pressed)
  uint16_t newPresses = currentKeyState & ~lastKeyState;
  
  lastKeyState = currentKeyState;
  
  if (newPresses == 0) {
    return '\0'; // No new key presses
  }
  
  // Find which bit is set (which key was pressed)
  // Return only if exactly one key is pressed
  int keyCount = 0;
  int keyBit = -1;
  
  for (int i = 0; i < 16; i++) {
    if (newPresses & (1 << i)) {
      keyCount++;
      keyBit = i;
    }
  }
  
  if (keyCount == 1 && keyBit >= 0) {
    return keyMap[keyBit];
  }
  
  return '\0'; // Multiple keys or no valid key
}

// Check if a specific key is currently held down
bool isKeyHeld(char key) {
  uint16_t currentKeyState = readKeypadState();
  
  // Find which bit corresponds to this key
  for (int i = 0; i < 16; i++) {
    if (keyMap[i] == key) {
      return (currentKeyState & (1 << i)) != 0;
    }
  }
  
  return false;
}

// ============================================================
// SETUP FUNCTION
// ============================================================

void setup() {
  // Initialize Serial for debugging
  Serial.begin(115200);
  delay(500); // Wait for serial to stabilize
  
  Serial.println("════════════════════════════════");
  Serial.println("REVOLUTION COUNTER v1.0");
  Serial.println("════════════════════════════════");
  
  // Load settings from EEPROM
  loadSettingsFromEEPROM();
  
  // Initialize I2C
  Wire.begin();
  
  // Configure motor driver pins
  pinMode(PIN_INA1, OUTPUT);
  pinMode(PIN_INA2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);
  
  // Stop motor initially
  digitalWrite(PIN_INA1, LOW);
  digitalWrite(PIN_INA2, LOW);
  analogWrite(PIN_PWMA, 0);
  
  // Configure encoder pins with pullups
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  
  // Attach encoder interrupts (Teensy 4.0 supports interrupts on all digital pins)
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR_B, CHANGE);
  
  // Initialize LCD with hd44780 library
  int status = lcd.begin(20, 4);
  if (status) {
    // LCD initialization failed
    Serial.print("LCD init FAILED! Error code: ");
    Serial.println(status);
    Serial.println("Check LCD wiring and I2C connection");
    // Continue anyway - some functions may still work
  } else {
    Serial.println("LCD initialized successfully!");
    Serial.print("LCD I2C Address: 0x");
    Serial.println(lcd.getProp(hd44780_I2Cexp::Prop_addr), HEX);
  }
  
  lcd.backlight();
  lcd.clear();
  
  // Display startup message
  lcd.setCursor(0, 0);
  lcd.print("Revolution Counter");
  lcd.setCursor(0, 1);
  lcd.print("v1.0  Press #=Menu");
  lcd.setCursor(0, 2);
  lcd.print("Teensy 4.0 + 2004A");
  lcd.setCursor(0, 3);
  lcd.print("Cal:");
  lcd.print((int)COUNTS_PER_REV);
  lcd.print(" cnt/rev");
  delay(2000);
  
  lcd.clear();
  lcd.setCursor(0, 1);
  lcd.print("      Ready!");
  lcd.setCursor(0, 2);
  lcd.print("**=Zero  #=Menu");
  delay(1000);
  
  // Initialize state
  currentState = ST_IDLE;
  
  // Initial display update
  updateDisplay();
  
  Serial.println("Revolution Counter Initialized");
  Serial.println("Counts per Rev: " + String(COUNTS_PER_REV));
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  readKeypad();
  updateStateMachine();
  updateMotionControl();
  updateRampControl();
  
  // Update display periodically
  if (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    updateDisplay();
    lastDisplayUpdate = millis();
  }
}

// ============================================================
// KEYPAD INPUT LAYER
// ============================================================

void readKeypad() {
  char key = getKeyPressed();
  
  if (key) {
    Serial.print("Key pressed: ");
    Serial.println(key);
    handleKeyPress(key);
  }
  
  // Continuously check for jog keys being held
  // Do this MORE frequently than general key reading
  if (currentState == ST_JOG_FORWARD) {
    bool cHeld = isKeyHeld('C');
    if (!cHeld) {
      // C key released - stop jogging FAST
      targetPWM = 0;
      currentPWM = 0;  // Immediate stop for jog mode
      analogWrite(PIN_PWMA, 0);  // Force PWM to 0 immediately
      currentState = ST_IDLE;
      Serial.println("Jog forward released - FAST STOP");
    }
  }
  else if (currentState == ST_JOG_BACKWARD) {
    bool dHeld = isKeyHeld('D');
    if (!dHeld) {
      // D key released - stop jogging FAST
      targetPWM = 0;
      currentPWM = 0;  // Immediate stop for jog mode
      analogWrite(PIN_PWMA, 0);  // Force PWM to 0 immediately
      currentState = ST_IDLE;
      Serial.println("Jog backward released - FAST STOP");
    }
  }
  // Also check if someone starts holding C or D without a press event
  else if (currentState == ST_IDLE) {
    // Check if jog keys are being held
    if (isKeyHeld('C')) {
      currentState = ST_JOG_FORWARD;
      targetPWM = JOG_SPEED;
      currentPWM = JOG_SPEED;  // INSTANT - bypass ramp
      analogWrite(PIN_PWMA, JOG_SPEED);  // Apply immediately
      lastMotorDirection = true;
      Serial.println("Jog forward (continuous detect)");
    }
    else if (isKeyHeld('D')) {
      currentState = ST_JOG_BACKWARD;
      targetPWM = JOG_SPEED;
      currentPWM = JOG_SPEED;  // INSTANT - bypass ramp
      analogWrite(PIN_PWMA, JOG_SPEED);  // Apply immediately
      lastMotorDirection = false;
      Serial.println("Jog backward (continuous detect)");
    }
  }
}

void handleKeyPress(char key) {
  // If in settings menu, route to settings handler
  if (currentState == ST_SETTINGS_MENU) {
    handleSettingsMenuKey(key);
    return;
  }
  
  // NUMBER KEYS (0-9)
  if (key >= '0' && key <= '9') {
    handleNumberKey(key);
  }
  // SPECIAL FUNCTION KEYS
  else if (key == '#') {
    handleNegativeToggle();
  }
  else if (key == '*') {
    handleClear();
  }
  else if (key == 'A') {
    handleRun();
  }
  else if (key == 'B') {
    handleStop();
  }
  else if (key == 'C') {
    handleJogForward();
  }
  else if (key == 'D') {
    handleJogBackward();
  }
}

void handleNumberKey(char key) {
  // Only accept input in ST_IDLE or ST_STOPPED states
  if (currentState != ST_IDLE && currentState != ST_STOPPED) {
    return;
  }
  
  // If in ST_STOPPED state, clear old target and start fresh
  if (currentState == ST_STOPPED) {
    inputBuffer = "";
    targetRevolutions = 0;
    currentState = ST_IDLE;
  }
  
  // Append digit to input buffer (limit to reasonable length)
  if (inputBuffer.length() < 6) {
    inputBuffer += key;
    targetRevolutions = inputBuffer.toInt();
    if (isNegative) {
      targetRevolutions = -targetRevolutions;
    }
    updateDisplay();
  }
}

void handleNegativeToggle() {
  Serial.println("# button pressed!");
  Serial.print("State: ");
  Serial.println(getStateName());
  Serial.print("inputBuffer.length(): ");
  Serial.println(inputBuffer.length());
  Serial.print("inputBuffer content: '");
  Serial.print(inputBuffer);
  Serial.println("'");
  Serial.print("targetRevolutions: ");
  Serial.println(targetRevolutions);
  
  // Only in ST_IDLE or ST_STOPPED
  if (currentState != ST_IDLE && currentState != ST_STOPPED) {
    Serial.println("Not in IDLE or STOPPED - ignoring");
    return;
  }
  
  // If no input in buffer, open settings menu!
  // (Don't check targetRevolutions - it might have leftover values)
  if (inputBuffer.length() == 0) {
    Serial.println("════════════════════════════════");
    Serial.println("*** ENTERING SETTINGS MENU ***");
    Serial.println("════════════════════════════════");
    
    // Clear everything to avoid confusion
    targetRevolutions = 0;
    targetCounts = 0;
    isNegative = false;
    
    enterSettingsMenu();
    displaySettingsMenu();
    return;
  }
  
  // Otherwise toggle negative direction (only when entering numbers)
  Serial.println("Toggling negative direction");
  isNegative = !isNegative;
  
  // Toggle the sign of current target
  if (targetRevolutions != 0) {
    targetRevolutions = -targetRevolutions;
  }
  
  Serial.print("Direction: ");
  Serial.println(isNegative ? "REVERSE" : "FORWARD");
  
  updateDisplay();
}

void handleClear() {
  // Ignored during running or jogging
  if (currentState == ST_RUNNING_TO_TARGET || 
      currentState == ST_RUNNING_CONTINUOUS ||
      currentState == ST_JOG_FORWARD || 
      currentState == ST_JOG_BACKWARD) {
    return;
  }
  
  unsigned long currentTime = millis();
  
  // Check for DOUBLE press (within 500ms)
  if (clearPressed && (currentTime - lastClearPress) < 500) {
    // DOUBLE PRESS - Zero everything
    inputBuffer = "";
    targetRevolutions = 0;
    targetCounts = 0;
    encoderCount = 0;
    isNegative = false;
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Position Reset");
    lcd.setCursor(0, 2);
    lcd.print("Press # for Menu");
    delay(1000);
    
    clearPressed = false;
    Serial.println("Position zeroed");
  } else {
    // SINGLE PRESS - Clear input only
    inputBuffer = "";
    targetRevolutions = 0;
    targetCounts = 0;
    isNegative = false;
    
    if (currentState == ST_STOPPED) {
      currentState = ST_IDLE;
    }
    
    clearPressed = true;
    lastClearPress = currentTime;
    Serial.println("Input cleared");
  }
  
  updateDisplay();
}

void handleRun() {
  if (currentState == ST_IDLE) {
    if (targetRevolutions != 0) {
      // Start run to target
      startPosition = encoderCount;
      targetCounts = (long)(targetRevolutions * COUNTS_PER_REV);
      currentState = ST_RUNNING_TO_TARGET;
      targetPWM = RUN_SPEED;
      
      // Set initial direction based on target
      lastMotorDirection = (targetRevolutions >= 0);
      
      Serial.println("Starting run to target: " + String(targetRevolutions) + " revs");
      Serial.println("Target counts: " + String(targetCounts));
      Serial.print("Initial direction: ");
      Serial.println(lastMotorDirection ? "FORWARD" : "REVERSE");
    } else {
      // Continuous mode
      currentState = ST_RUNNING_CONTINUOUS;
      targetPWM = RUN_SPEED;
      lastMotorDirection = true; // Default forward
      Serial.println("Starting continuous mode");
    }
  }
  else if (currentState == ST_STOPPED) {
    // Resume
    currentState = ST_RUNNING_TO_TARGET;
    targetPWM = RUN_SPEED;
    Serial.println("Resuming");
  }
  else if (currentState == ST_RUNNING_TO_TARGET) {
    // Check if job completed, if so repeat
    long currentPosition = encoderCount - startPosition;
    if (abs(currentPosition - targetCounts) <= STOP_TOLERANCE) {
      // Restart the same job
      startPosition = encoderCount;
      targetCounts = (long)(targetRevolutions * COUNTS_PER_REV);
      currentState = ST_RUNNING_TO_TARGET;
      targetPWM = RUN_SPEED;
      lastMotorDirection = (targetRevolutions >= 0);
      Serial.println("Repeating job");
    }
  }
  else if (currentState == ST_JOG_FORWARD || currentState == ST_JOG_BACKWARD) {
    // Stop jog and start run if target exists
    if (targetRevolutions != 0) {
      startPosition = encoderCount;
      targetCounts = (long)(targetRevolutions * COUNTS_PER_REV);
      currentState = ST_RUNNING_TO_TARGET;
      targetPWM = RUN_SPEED;
      lastMotorDirection = (targetRevolutions >= 0);
      Serial.println("Jog to run");
    } else {
      currentState = ST_IDLE;
      targetPWM = 0;
    }
  }
  // ST_RUNNING_CONTINUOUS - no effect
}

void handleStop() {
  // Stop from any running state
  if (currentState == ST_RUNNING_TO_TARGET || 
      currentState == ST_RUNNING_CONTINUOUS ||
      currentState == ST_JOG_FORWARD || 
      currentState == ST_JOG_BACKWARD) {
    
    targetPWM = 0;
    
    if (currentState == ST_RUNNING_TO_TARGET) {
      currentState = ST_STOPPED;
      Serial.println("Stopped - can resume");
    } else {
      currentState = ST_IDLE;
      Serial.println("Stopped");
    }
  }
  // In ST_IDLE - no effect
}

void handleJogForward() {
  // Enter jog forward mode
  currentState = ST_JOG_FORWARD;
  targetPWM = JOG_SPEED;
  currentPWM = JOG_SPEED;  // INSTANT - bypass ramp for jog
  analogWrite(PIN_PWMA, JOG_SPEED);  // Apply immediately
  lastMotorDirection = true;
  Serial.print("→ Jog forward START | PWM set to ");
  Serial.println(JOG_SPEED);
}

void handleJogBackward() {
  // Enter jog backward mode
  currentState = ST_JOG_BACKWARD;
  targetPWM = JOG_SPEED;
  currentPWM = JOG_SPEED;  // INSTANT - bypass ramp for jog
  analogWrite(PIN_PWMA, JOG_SPEED);  // Apply immediately
  lastMotorDirection = false;
  Serial.print("← Jog backward START | PWM set to ");
  Serial.println(JOG_SPEED);
}

// ============================================================
// STATE MACHINE UPDATE
// ============================================================

void updateStateMachine() {
  switch (currentState) {
    case ST_IDLE:
      // Nothing to do, waiting for input
      break;
      
    case ST_SETTINGS_MENU:
      // In settings menu - no motion control
      targetPWM = 0; // Ensure motor is stopped
      break;
      
    case ST_RUNNING_TO_TARGET:
      {
        // Simple approach with hysteresis to prevent oscillation
        // Use tighter tolerance to stop, looser tolerance to restart
        
        long currentPosition = encoderCount - startPosition;
        long error = targetCounts - currentPosition;
        long absError = abs(error);
        
        // DEBUG OUTPUT
        static unsigned long lastDebug = 0;
        if (millis() - lastDebug > 100) {
          lastDebug = millis();
          Serial.print("Pos: ");
          Serial.print((float)encoderCount / COUNTS_PER_REV, 3);
          Serial.print(" | Tgt: ");
          Serial.print((float)(startPosition + targetCounts) / COUNTS_PER_REV, 3);
          Serial.print(" | Err: ");
          Serial.print(error);
          Serial.print(" (");
          Serial.print((float)error / COUNTS_PER_REV, 3);
          Serial.print(" rev) | PWM: ");
          Serial.print(currentPWM);
        }
        
        // If motor is stopped, check if we're done
        if (currentPWM == 0) {
          if (absError <= STOP_TOLERANCE) {
            // Within tolerance and stopped - DONE!
            currentState = ST_IDLE;
            
            Serial.println(" | ✓ DONE!");
            Serial.println("════════════════════════════════");
            Serial.println("✓ TARGET REACHED!");
            Serial.print("Final: ");
            Serial.print((float)encoderCount / COUNTS_PER_REV, 3);
            Serial.print(" revs | Error: ");
            Serial.print(error);
            Serial.print(" counts (");
            Serial.print((float)error / COUNTS_PER_REV, 3);
            Serial.println(" rev)");
            Serial.println("════════════════════════════════");
            return;
          } 
          else if (absError > RESTART_TOLERANCE) {
            // Error too large - need to correct
            Serial.println(" | Error too large, restarting...");
            // Will set PWM below
          } 
          else {
            // Error is between STOP and RESTART tolerance
            // Motor is stopped, error acceptable - just stay stopped
            Serial.println(" | Acceptable - staying stopped");
            return;
          }
        } else {
          Serial.println(""); // End debug line
        }
        
        // Determine which direction we need to go
        bool needToGoForward = (error > 0);
        
        // If we're within stop tolerance, start stopping
        if (absError <= STOP_TOLERANCE) {
          targetPWM = 0;
          return;
        }
        
        // Need to move - set direction
        if (needToGoForward != lastMotorDirection) {
          Serial.println(needToGoForward ? "→→ REVERSE to FORWARD" : "←← FORWARD to REVERSE");
          lastMotorDirection = needToGoForward;
        }
        
        // Set speed based on error magnitude
        if (absError > SLOW_ZONE) {
          targetPWM = RUN_SPEED;
        } 
        else if (absError > CRAWL_ZONE) {
          targetPWM = SLOW_SPEED;
        } 
        else {
          targetPWM = CRAWL_SPEED;
        }
      }
      break;
      
    case ST_RUNNING_CONTINUOUS:
      // Just keep running until stopped
      break;
      
    case ST_STOPPED:
      // Waiting for resume or new command
      break;
      
    case ST_JOG_FORWARD:
    case ST_JOG_BACKWARD:
      // Handled by key release detection in readKeypad()
      break;
  }
}

// ============================================================
// MOTION CONTROL LAYER
// ============================================================

void updateMotionControl() {
  // Determine direction based on state
  bool motorForward = lastMotorDirection; // Use the direction set by state machine
  
  // Debug for jog mode
  static unsigned long lastJogDebug = 0;
  bool isJogging = (currentState == ST_JOG_FORWARD || currentState == ST_JOG_BACKWARD);
  
  // Only update direction for states that need specific directions
  if (targetPWM > 0) {
    switch (currentState) {
      case ST_RUNNING_TO_TARGET:
        // Direction is set by state machine based on error
        // Use lastMotorDirection (already set in state machine)
        break;
        
      case ST_RUNNING_CONTINUOUS:
        // Use target sign for continuous mode
        motorForward = (targetRevolutions >= 0);
        lastMotorDirection = motorForward;
        break;
        
      case ST_JOG_FORWARD:
        motorForward = true;
        lastMotorDirection = true;
        if (millis() - lastJogDebug > 500) {
          Serial.print("Jog FWD | PWM:");
          Serial.print(currentPWM);
          Serial.print(" Dir:");
          Serial.println(motorForward ? "FWD" : "REV");
          lastJogDebug = millis();
        }
        break;
        
      case ST_JOG_BACKWARD:
        motorForward = false;
        lastMotorDirection = false;
        if (millis() - lastJogDebug > 500) {
          Serial.print("Jog REV | PWM:");
          Serial.print(currentPWM);
          Serial.print(" Dir:");
          Serial.println(motorForward ? "FWD" : "REV");
          lastJogDebug = millis();
        }
        break;
        
      default:
        // For IDLE/STOPPED, keep last direction
        break;
    }
  }
  
  // Set motor direction
  setMotorDirection(lastMotorDirection);
}

void setMotorDirection(bool forward) {
  static bool lastSetDirection = true;
  
  // Only log direction changes to avoid spam
  if (forward != lastSetDirection) {
    Serial.print("Direction change: ");
    Serial.println(forward ? "FORWARD" : "REVERSE");
    lastSetDirection = forward;
  }
  
  if (forward) {
    // Forward: INA1=HIGH, INA2=LOW
    digitalWrite(PIN_INA1, HIGH);
    digitalWrite(PIN_INA2, LOW);
  } else {
    // Reverse: INA1=LOW, INA2=HIGH
    digitalWrite(PIN_INA1, LOW);
    digitalWrite(PIN_INA2, HIGH);
  }
}

// ============================================================
// RAMP CONTROL SYSTEM
// ============================================================

void updateRampControl() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastRampUpdate >= RAMP_INTERVAL) {
    lastRampUpdate = currentTime;
    
    // Skip ramping for jog modes - they set PWM instantly
    bool isJogging = (currentState == ST_JOG_FORWARD || currentState == ST_JOG_BACKWARD);
    if (isJogging) {
      // Jog mode - PWM already set instantly, just maintain it
      analogWrite(PIN_PWMA, currentPWM);
      return;
    }
    
    // Gradually adjust currentPWM toward targetPWM (for non-jog states)
    if (currentPWM < targetPWM) {
      currentPWM += RAMP_STEP;
      if (currentPWM > targetPWM) {
        currentPWM = targetPWM;
      }
    } 
    else if (currentPWM > targetPWM) {
      currentPWM -= RAMP_STEP;
      if (currentPWM < targetPWM) {
        currentPWM = targetPWM;
      }
    }
    
    // Apply PWM to motor (Teensy 4.0 uses 8-bit PWM by default)
    analogWrite(PIN_PWMA, currentPWM);
  }
}

// ============================================================
// DISPLAY SYSTEM
// ============================================================

// ============================================================
// EEPROM FUNCTIONS
// ============================================================

struct Settings {
  uint16_t magic;          // Magic number to verify valid data
  uint8_t version;         // Settings version
  int runSpeed;
  int slowSpeed;
  int crawlSpeed;
  int jogSpeed;
  int rampStep;
  long slowZone;
  long crawlZone;
  long stopTolerance;
  long restartTolerance;
  float countsPerRev;
};

void saveSettingsToEEPROM() {
  Settings settings;
  settings.magic = EEPROM_MAGIC;
  settings.version = EEPROM_VERSION;
  settings.runSpeed = RUN_SPEED;
  settings.slowSpeed = SLOW_SPEED;
  settings.crawlSpeed = CRAWL_SPEED;
  settings.jogSpeed = JOG_SPEED;
  settings.rampStep = RAMP_STEP;
  settings.slowZone = SLOW_ZONE;
  settings.crawlZone = CRAWL_ZONE;
  settings.stopTolerance = STOP_TOLERANCE;
  settings.restartTolerance = RESTART_TOLERANCE;
  settings.countsPerRev = COUNTS_PER_REV;
  
  EEPROM.put(EEPROM_START_ADDR, settings);
  
  Serial.println("════════════════════════════════");
  Serial.println("SETTINGS SAVED TO EEPROM");
  Serial.println("════════════════════════════════");
}

void loadSettingsFromEEPROM() {
  Settings settings;
  EEPROM.get(EEPROM_START_ADDR, settings);
  
  // Verify magic number and version
  if (settings.magic == EEPROM_MAGIC && settings.version == EEPROM_VERSION) {
    RUN_SPEED = settings.runSpeed;
    SLOW_SPEED = settings.slowSpeed;
    CRAWL_SPEED = settings.crawlSpeed;
    JOG_SPEED = settings.jogSpeed;
    RAMP_STEP = settings.rampStep;
    SLOW_ZONE = settings.slowZone;
    CRAWL_ZONE = settings.crawlZone;
    STOP_TOLERANCE = settings.stopTolerance;
    RESTART_TOLERANCE = settings.restartTolerance;
    COUNTS_PER_REV = settings.countsPerRev;
    
    Serial.println("════════════════════════════════");
    Serial.println("SETTINGS LOADED FROM EEPROM");
    Serial.println("════════════════════════════════");
    return;
  }
  
  Serial.println("No valid settings found - using defaults");
}

void resetToDefaults() {
  RUN_SPEED = 220;
  SLOW_SPEED = 80;
  CRAWL_SPEED = 50;
  JOG_SPEED = 180;
  RAMP_STEP = 2;
  SLOW_ZONE = 3200;
  CRAWL_ZONE = 800;
  STOP_TOLERANCE = 100;
  RESTART_TOLERANCE = 200;
  COUNTS_PER_REV = 403.2;
  
  Serial.println("════════════════════════════════");
  Serial.println("FACTORY RESET - DEFAULTS RESTORED");
  Serial.println("════════════════════════════════");
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Factory Reset!");
  lcd.setCursor(0, 1);
  lcd.print("Defaults Restored");
  lcd.setCursor(0, 3);
  lcd.print("Press # to Save");
  delay(2000);
}

// ============================================================
// SETTINGS MENU FUNCTIONS
// ============================================================

void enterSettingsMenu() {
  currentState = ST_SETTINGS_MENU;
  currentMenuItem = 0;
  inEditMode = false;
  targetPWM = 0; // Stop motor
  
  lcd.clear();
  Serial.println("════════════════════════════════");
  Serial.println("SETTINGS MENU");
  Serial.println("════════════════════════════════");
}

void exitSettingsMenu() {
  currentState = ST_IDLE;
  lcd.clear();
  Serial.println("Settings menu exited");
}

int getCurrentValue(int menuItem) {
  switch(menuItem) {
    case 0: return RUN_SPEED;
    case 1: return SLOW_SPEED;
    case 2: return CRAWL_SPEED;
    case 3: return JOG_SPEED;
    case 4: return RAMP_STEP;
    case 5: return (int)SLOW_ZONE;
    case 6: return (int)CRAWL_ZONE;
    case 7: return (int)STOP_TOLERANCE;
    case 8: return (int)RESTART_TOLERANCE;
    case 9: return (int)COUNTS_PER_REV;
    default: return 0;
  }
}

void setCurrentValue(int menuItem, int value) {
  switch(menuItem) {
    case 0: RUN_SPEED = constrain(value, 50, 255); break;
    case 1: SLOW_SPEED = constrain(value, 30, 200); break;
    case 2: CRAWL_SPEED = constrain(value, 20, 150); break;
    case 3: JOG_SPEED = constrain(value, 50, 255); break;
    case 4: RAMP_STEP = constrain(value, 1, 20); break;
    case 5: SLOW_ZONE = constrain(value, 200, 8000); break;
    case 6: CRAWL_ZONE = constrain(value, 100, 3000); break;
    case 7: STOP_TOLERANCE = constrain(value, 10, 500); break;
    case 8: RESTART_TOLERANCE = constrain(value, 50, 1000); break;
    case 9: COUNTS_PER_REV = constrain(value, 100, 5000); break;  // NEW
  }
  
  Serial.print("Set ");
  Serial.print(menuItems[menuItem]);
  Serial.print(" = ");
  Serial.println(value);
}

int getAdjustStep(int menuItem) {
  // Return appropriate step size for each parameter
  switch(menuItem) {
    case 0: case 1: case 2: case 3: return 10; // Speeds: ±10 PWM
    case 4: return 1; // Ramp step: ±1
    case 5: case 6: return 100; // Zones: ±100 counts
    case 7: case 8: return 10; // Tolerances: ±10 counts
    case 9: return 10; // Counts per rev: ±10
    default: return 1;
  }
}

void displaySettingsMenu() {
  lcd.clear();
  
  // SAVE SETTINGS screen
  if (currentMenuItem == MENU_ITEMS - 2) {
    lcd.setCursor(0, 0);
    lcd.print(">>> SAVE SETTINGS <<<");
    lcd.setCursor(0, 1);
    lcd.print("Save to EEPROM?");
    lcd.setCursor(0, 2);
    lcd.print("A=Save  B=Cancel");
    lcd.setCursor(0, 3);
    lcd.print("D=Exit  ****=Reset");
    return;
  }
  
  // EXIT screen  
  if (currentMenuItem == MENU_ITEMS - 1) {
    lcd.setCursor(0, 0);
    lcd.print(">>> EXIT MENU <<<");
    lcd.setCursor(0, 1);
    lcd.print("Exit without saving?");
    lcd.setCursor(0, 2);
    lcd.print("A=Exit  B=Cancel");
    lcd.setCursor(0, 3);
    lcd.print("#=SaveExit D=Exit");
    return;
  }
  
  // Regular setting item
  int value = getCurrentValue(currentMenuItem);
  
  // Line 1: Menu item name with edit indicator
  lcd.setCursor(0, 0);
  if (inEditMode) {
    lcd.print(">> ");
    lcd.print(menuItems[currentMenuItem]);
  } else {
    lcd.print(menuItems[currentMenuItem]);
  }
  
  // Line 2: Current value with units
  lcd.setCursor(0, 1);
  lcd.print("Value: ");
  lcd.print(value);
  
  // Add units
  if (currentMenuItem < 4) {
    lcd.print(" PWM");
  } else if (currentMenuItem == 4) {
    lcd.print(" /20ms");
  } else if (currentMenuItem == 9) {
    lcd.print(" cnt/rev");
  } else {
    lcd.print(" cnt");
  }
  
  // Line 3: SAVE BUTTON - ALWAYS PROMINENT!
  lcd.setCursor(0, 2);
  if (inEditMode) {
    // In edit mode
    lcd.print("1=+  2=-  A=Save");
  } else {
    // In navigation mode - SAVE PROMINENT!
    lcd.print("#=SAVE  D=Exit");
  }
  
  // Line 4: Navigation buttons
  lcd.setCursor(0, 3);
  if (inEditMode) {
    lcd.print("B=Cancel");
  } else {
    lcd.print("A=Edit B=Next C=Prev");
  }
}

void handleSettingsMenuKey(char key) {
  // # button = QUICK SAVE from anywhere (top priority!)
  if (key == '#' && !inEditMode) {
    saveSettingsToEEPROM();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("SETTINGS SAVED!");
    lcd.setCursor(0, 2);
    lcd.print("Press any key...");
    delay(1500);
    displaySettingsMenu();
    return;
  }
  
  // D button = QUICK EXIT from anywhere in menu
  if (key == 'D') {
    Serial.println("Quick exit from menu (D pressed)");
    exitSettingsMenu();
    return;
  }
  
  // SAVE SETTINGS screen
  if (currentMenuItem == MENU_ITEMS - 2) {
    if (key == 'A') {
      // Save settings
      saveSettingsToEEPROM();
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("SETTINGS SAVED!");
      lcd.setCursor(0, 2);
      lcd.print("Press any key...");
      delay(1500);
      displaySettingsMenu();
    } else if (key == 'B') {
      // Cancel - go back
      currentMenuItem--;
      displaySettingsMenu();
    } else if (key == '*') {
      // Check for quadruple * press for factory reset
      static int resetPressCount = 0;
      static unsigned long lastResetPress = 0;
      
      if (millis() - lastResetPress < 1000) {
        resetPressCount++;
        if (resetPressCount >= 4) {
          resetToDefaults();
          resetPressCount = 0;
          currentMenuItem = 0;
          displaySettingsMenu();
        }
      } else {
        resetPressCount = 1;
      }
      lastResetPress = millis();
    }
    return;
  }
  
  // EXIT screen
  if (currentMenuItem == MENU_ITEMS - 1) {
    if (key == 'A') {
      // Exit without saving
      exitSettingsMenu();
    } else if (key == 'B' || key == 'C') {
      // Cancel - go back
      currentMenuItem--;
      displaySettingsMenu();
    } else if (key == '#') {
      // Save and exit
      saveSettingsToEEPROM();
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("SAVED & EXITING!");
      delay(1000);
      exitSettingsMenu();
    }
    return;
  }
  
  // Regular menu items
  if (inEditMode) {
    // In edit mode
    int currentValue = getCurrentValue(currentMenuItem);
    int step = getAdjustStep(currentMenuItem);
    
    if (key == '1') {
      // Increase value
      setCurrentValue(currentMenuItem, currentValue + step);
      displaySettingsMenu();
    }
    else if (key == '2') {
      // Decrease value
      setCurrentValue(currentMenuItem, currentValue - step);
      displaySettingsMenu();
    }
    else if (key == 'A') {
      // Save and exit edit mode
      inEditMode = false;
      displaySettingsMenu();
      Serial.println("Value saved (RAM only - press # on EXIT to save to EEPROM)");
    }
    else if (key == 'B') {
      // Cancel edit
      inEditMode = false;
      displaySettingsMenu();
      Serial.println("Edit cancelled");
    }
  } else {
    // In navigation mode
    if (key == 'A') {
      // Enter edit mode
      inEditMode = true;
      displaySettingsMenu();
    }
    else if (key == 'B') {
      // Next item
      currentMenuItem++;
      if (currentMenuItem >= MENU_ITEMS) {
        currentMenuItem = 0;
      }
      displaySettingsMenu();
    }
    else if (key == 'C') {
      // Previous item
      currentMenuItem--;
      if (currentMenuItem < 0) {
        currentMenuItem = MENU_ITEMS - 1;
      }
      displaySettingsMenu();
    }
    // Note: D and # are handled at top of function for global access
  }
}

// ============================================================
// DISPLAY SYSTEM
// ============================================================

void updateDisplay() {
  // Don't update if in settings menu (menu has its own display)
  if (currentState == ST_SETTINGS_MENU) {
    return;
  }
  
  lcd.clear();
  
  // Line 1: Rev Count (target)
  lcd.setCursor(0, 0);
  lcd.print("Target: ");
  if (isNegative && inputBuffer.length() > 0 && targetRevolutions == 0) {
    lcd.print("-");
  }
  lcd.print(targetRevolutions);
  lcd.print(" rev");
  
  // Line 2: Current Rev (actual position)
  lcd.setCursor(0, 1);
  lcd.print("Current: ");
  float currentRev = (float)encoderCount / COUNTS_PER_REV;
  lcd.print(currentRev, 2); // 2 decimal places
  lcd.print(" rev");
  
  // Line 3: State
  lcd.setCursor(0, 2);
  lcd.print("State: ");
  lcd.print(getStateName());
  
  // Line 4: PWM level (motor speed indicator)
  lcd.setCursor(0, 3);
  lcd.print("PWM: ");
  lcd.print(currentPWM);
  lcd.print("/");
  lcd.print(MAX_PWM);
  
  // Show percentage
  int pwmPercent = (currentPWM * 100) / MAX_PWM;
  lcd.print(" (");
  lcd.print(pwmPercent);
  lcd.print("%)");
}

// ============================================================
// UTILITY FUNCTIONS
// ============================================================

float getCurrentRevolutions() {
  return (float)encoderCount / COUNTS_PER_REV;
}

long getTargetCounts() {
  return (long)(targetRevolutions * COUNTS_PER_REV);
}

String getStateName() {
  switch (currentState) {
    case ST_IDLE: return "IDLE";
    case ST_RUNNING_TO_TARGET: return "RUNNING";
    case ST_RUNNING_CONTINUOUS: return "CONTINUOUS";
    case ST_STOPPED: return "STOPPED";
    case ST_JOG_FORWARD: return "JOG_FWD";
    case ST_JOG_BACKWARD: return "JOG_REV";
    case ST_SETTINGS_MENU: return "SETTINGS";
    default: return "UNKNOWN";
  }
}

// ============================================================
// END OF PROGRAM
// ============================================================
