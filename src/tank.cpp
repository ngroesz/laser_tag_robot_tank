#include "tank.h"

#include "TinyIRReceiver.hpp"
#include "TinyIRSender.hpp"

// initalize global variables
volatile bool _turret_encoder_interrupt_flag = false;
volatile bool _turret_calibration_interrupt_flag = false;
volatile uint8_t _bump_front_interrupt_flag = 0;
volatile uint8_t _bump_rear_interrupt_flag = 0;
volatile bool _left_wheel_encoder_interrupt_flag = false;
volatile bool _right_wheel_encoder_interrupt_flag = false;
volatile bool _ir_command_received = false;
volatile uint16_t _ir_command;

void _turret_encoder_interrupt() { _turret_encoder_interrupt_flag = true; }

void _turret_calibration_interrupt() {
  _turret_calibration_interrupt_flag = true;
}

void _left_wheel_encoder_interrupt() {
  _left_wheel_encoder_interrupt_flag = true;
}

void _right_wheel_encoder_interrupt() {
  _right_wheel_encoder_interrupt_flag = true;
}

void _bump_front_interrupt() {
  _bump_front_interrupt_flag =
      getPinChangeInterruptTrigger(digitalPinToPCINT(BUMP_PIN_FRONT));
}

void _bump_rear_interrupt() {
  _bump_rear_interrupt_flag =
      getPinChangeInterruptTrigger(digitalPinToPCINT(BUMP_PIN_REAR));
}

void handleReceivedTinyIRData() {
  if (TinyIRReceiverData.Flags != IRDATA_FLAGS_IS_REPEAT &&
     TinyIRReceiverData.Flags != IRDATA_FLAGS_PARITY_FAILED) {
    _ir_command_received = true;
    _ir_command = TinyIRReceiverData.Command;
  }
}

void Tank::initialize() {
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Tank initializing ..."));
#endif

  // initialize LEDs
  uint8_t pins[] = {LED_PIN_1, LED_PIN_2, LED_PIN_3};
  _tank_led.setup(pins, 3, LOW);
  _tank_led.on(0);

  // initialize motors
  digitalWrite(MOTOR_PWM_PIN, 0);
  digitalWrite(SHIFT_CLEAR_PIN, 0);
  digitalWrite(SHIFT_CLOCK_PIN, 0);
  digitalWrite(SHIFT_DATA_PIN, 0);
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  pinMode(SHIFT_CLEAR_PIN, OUTPUT);
  pinMode(SHIFT_CLOCK_PIN, OUTPUT);
  pinMode(SHIFT_DATA_PIN, OUTPUT);

  // it can happen that the shift register is in a state that is engaging the motors, on startup.
  // this command shuts them off.
  _write_motor_control_code(0);

  _left_motor_status = {.direction = stop,
                        .requested_direction = stop,
                        .last_direction = stop,
                        .direction_change_requested = false,
                        .direction_change_request_millis = 0,
                        .last_encoder_millis = 0};
  _right_motor_status = {.direction = stop,
                         .requested_direction = stop,
                         .last_direction = stop,
                         .direction_change_requested = false,
                         .direction_change_request_millis = 0,
                         .last_encoder_millis = 0};
  _turret_motor_status = {.direction = stop,
                          .requested_direction = stop,
                          .last_direction = stop,
                          .direction_change_requested = false,
                          .direction_change_request_millis = 0,
                          .last_encoder_millis = 0};
  _motor_stall_detection_enabled = true;

  _tank_led.on(1);

  // initialize bump detectors
  pinMode(BUMP_PIN_FRONT, INPUT_PULLUP);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(BUMP_PIN_FRONT),
                           _bump_front_interrupt, CHANGE);
  pinMode(BUMP_PIN_REAR, INPUT_PULLUP);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(BUMP_PIN_REAR),
                           _bump_rear_interrupt, CHANGE);

  // initalize wheel encoders
  pinMode(WHEEL_ENCODER_PIN_LEFT, INPUT_PULLUP);
  attachPinChangeInterrupt(
      digitalPinToPinChangeInterrupt(WHEEL_ENCODER_PIN_LEFT),
      _left_wheel_encoder_interrupt, CHANGE);

  pinMode(WHEEL_ENCODER_PIN_RIGHT, INPUT_PULLUP);
  attachPinChangeInterrupt(
      digitalPinToPinChangeInterrupt(WHEEL_ENCODER_PIN_RIGHT),
      _right_wheel_encoder_interrupt, CHANGE);

  // initialize turret encoder and turret calibration
  pinMode(TURRET_ENCODER_PIN, INPUT_PULLUP);
  attachPCINT(digitalPinToPCINT(TURRET_ENCODER_PIN), _turret_encoder_interrupt,
              CHANGE);

  pinMode(TURRET_CALIBRATION_PIN, INPUT_PULLUP);
  attachPCINT(digitalPinToPCINT(TURRET_CALIBRATION_PIN),
              _turret_calibration_interrupt, FALLING);

  // TODO: I think that I should create an InternalTankStatus data structure
  _bump_status.bump_front = 0;
  _bump_status.bump_rear = 0;

  // initialize IR receiver
  if (!initPCIInterruptForTinyReceiver()) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("could not initialize IR"));
#endif
  }

  _tank_led.on(2);

#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("... tank initialized."));
#endif
}

void Tank::initialize_battle_status() {
#ifdef SOUND_ENABLED
  tone(SPEAKER_PIN, 880, 500);
#endif

#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Battle initializing."));
#endif

  _battle_status.status = _active;
  _battle_status.hit_count = 0;
  _battle_status.last_hit_millis = 0;
}

void Tank::setup_routine() {
#ifdef SOUND_ENABLED
  tone(SPEAKER_PIN, 220, 500);
#endif

  _tank_led.all_off();
  _tank_led.blink(0);

#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Waiting for IR command ASTERISK to start turret calibration"));
#endif

  do {
    loop();
  } while (_ir_status.last_command != IR_CODE_ASTERISK);
  _ir_status.last_command = 0;

  _tank_led.all_off();
  _tank_led.blink(1);

  // turret_calibrate will not return until turret is calibrated
  turret_calibrate();

#ifdef SOUND_ENABLED
  tone(SPEAKER_PIN, 440, 500);
#endif

  _tank_led.all_off();
  _tank_led.blink(2);

#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Waiting for IR command OK to begin battle"));
#endif

  do {
    loop();
  } while (_ir_status.last_command != IR_CODE_OK);
  _ir_status.last_command = 0;

  initialize_battle_status();
  _set_leds_to_hit_count();
}

void Tank::loop() {
  uint32_t current_millis = millis();

  _process_interrupt_flags(millis());
  _update_motors(current_millis);
  _tank_led.loop();
}

TankStatus Tank::get_status() { return _tank_status; }

void Tank::set_bump_front_callback(CallbackFunctionWithBool callback) {
  _bump_front_callback = callback;
}

void Tank::set_bump_rear_callback(CallbackFunctionWithBool callback) {
  _bump_rear_callback = callback;
}

void Tank::set_ir_command_callback(CallbackFunctionWithInt callback) {
  _ir_status.ir_command_callback = callback;
}

void Tank::set_hit_callback(CallbackFunctionWithInt callback) {
  _hit_callback = callback;
}

void Tank::fire() {
  if (!_tank_is_active()) {
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Refusing to fire."));
#endif
    return;
  }

  if (_last_fire_millis + RELOAD_MILLIS > millis()) {
    sendNEC(IR_SEND_PIN, 0x0, IR_CODE_ASTERISK, 0);
#ifdef SOUND_ENABLED
    tone(SPEAKER_PIN, 150, 750);
#endif
  }

  // it is intentional that _last_fire_millis is set whether or not the tank
  // actually fired. this is to prevent bots from spamming the fire() button
  _last_fire_millis = millis();
}

void Tank::drive_forward(const uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.drive_target_degrees = -1;
  _drive(forward, forward, speed);
}

void Tank::drive_forward_target(const int16_t target_distance,
                                CallbackFunction target_callback,
                                const uint8_t speed) {
  _tank_status.wheel_encoder_count_left = 0;
  _tank_status.wheel_encoder_count_right = 0;
  _tank_status.drive_target_distance_reached = false;
  _tank_status.drive_target_distance = target_distance;
  _drive_target_callback = target_callback;
  _drive(forward, forward, speed);
}

void Tank::drive_reverse(const uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.drive_target_degrees = -1;
  _drive(reverse, reverse, speed);
}

void Tank::drive_reverse_target(const int16_t target_distance,
                                CallbackFunction target_callback,
                                const uint8_t speed) {
  _tank_status.wheel_encoder_count_left = 0;
  _tank_status.wheel_encoder_count_right = 0;
  _tank_status.drive_target_distance_reached = false;
  _tank_status.drive_target_distance = -target_distance;
  _drive_target_callback = target_callback;
  _drive(reverse, reverse, speed);
}

void Tank::drive_turn_left(uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.drive_target_degrees = -1;
  _drive(reverse, forward, speed);
}

void Tank::drive_turn_right(uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.drive_target_degrees = -1;
  _drive(forward, reverse, speed);
}

void Tank::drive_turn_degrees(int16_t degrees, CallbackFunction target_callback,
                              uint8_t speed) {
  int16_t normalized_degrees = normalize_angle(degrees);
  if (normalized_degrees > 0 && normalized_degrees <= 180) {
    drive_turn_right_degrees(normalized_degrees, target_callback, speed);
  } else {
    drive_turn_left_degrees(normalized_degrees, target_callback, speed);
  }
}

void Tank::drive_turn_left_degrees(int16_t degrees,
                                   CallbackFunction target_callback,
                                   uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.wheel_encoder_count_left = 0;
  _tank_status.wheel_encoder_count_right = 0;
  // TODO: this variable is not currently being used. But it might be used in
  // TankStatus I dunno, could be kinda pointless since we already have callback
  // functionality
  _tank_status.drive_target_degrees_reached = false;
  _tank_status.drive_target_degrees = -degrees % 360;
  _drive_target_callback = target_callback;
  _drive(reverse, forward, speed);
}

void Tank::drive_turn_right_degrees(int16_t degrees,
                                    CallbackFunction target_callback,
                                    uint8_t speed) {
  _tank_status.drive_target_distance = 0;
  _tank_status.wheel_encoder_count_left = 0;
  _tank_status.wheel_encoder_count_right = 0;
  _tank_status.drive_target_degrees_reached = false;
  _tank_status.drive_target_degrees = degrees % 360;
  _drive_target_callback = target_callback;
  _drive(forward, reverse, speed);
}

void Tank::drive_stop() {
  _tank_status.drive_target_distance = 0;
  _tank_status.drive_target_degrees = -1;
  _requested_speed = 0;
  _drive_stop();
}

void Tank::turret_calibrate() {
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("turret calibration"));
#endif
  _turret_status.calibrated = false;

  turret_left();

  do {
    loop();
  } while (!_turret_status.calibrated);

  turret_stop();
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("turret has been calibrated"));
#endif
}

void Tank::turret_set_calibrated() {
  _turret_status.calibrated = true;
  _turret_status.encoder_count = 0;
}

void Tank::turret_left() {
  _turret_status.has_target = false;
  _turret_status.target_callback = NULL;
  _turret_left();
}

void Tank::turret_right() {
  _turret_status.has_target = false;
  _turret_status.target_callback = NULL;
  _turret_right();
}

void Tank::turret_left_degrees(const uint16_t degrees) {
  turret_left_degrees(degrees, NULL);
}

void Tank::turret_right_degrees(const uint16_t degrees) {
  turret_right_degrees(degrees, NULL);
}

void Tank::turret_left_degrees(const uint16_t degrees,
                               CallbackFunction target_callback) {
  _turret_status.has_target = true;
  _turret_status.target_direction = left;
  _turret_status.target_encoder_count =
      _turret_status.encoder_count - round(degrees * TURRET_GEAR_RATIO);
  _turret_status.target_callback = target_callback;
  _turret_left();
}

void Tank::turret_right_degrees(const uint16_t degrees,
                                CallbackFunction target_callback) {
  _turret_status.has_target = true;
  _turret_status.target_direction = right;
  _turret_status.target_encoder_count =
      _turret_status.encoder_count + round(degrees * TURRET_GEAR_RATIO);
  _turret_status.target_callback = target_callback;
  _turret_right();
}

void Tank::turret_set_degrees(const uint16_t target_degrees) {
  int16_t current_degrees = turret_get_degrees();

  // refuse to do anything if turret is not calibrated
  if (current_degrees == -1) {
    return;
  }

  _turret_status.has_target = true;
  int16_t clockwise_degrees =
      360 - normalize_angle(current_degrees - target_degrees);
  int16_t counter_clockwise_degrees =
      normalize_angle(current_degrees - target_degrees);

  // if turning clockwise (right) gets us to target_degrees in 180 degrees or
  // less, let's do that
  if (clockwise_degrees <= 180) {
    _turret_status.target_direction = right;
    _turret_status.target_encoder_count =
        _turret_status.encoder_count +
        round(clockwise_degrees * TURRET_GEAR_RATIO);
    _turret_right();
    // otherwise, we will turn counter-clockwise (left)
  } else {
    _turret_status.target_direction = left;
    _turret_status.target_encoder_count =
        _turret_status.encoder_count -
        round(counter_clockwise_degrees * TURRET_GEAR_RATIO);
    _turret_left();
  }
}

void Tank::turret_set_degrees(const uint16_t target_degrees,
                              CallbackFunction target_callback) {
  _turret_status.target_callback = target_callback;
  turret_set_degrees(target_degrees);
}

void Tank::turret_stop() {
  _turret_status.has_target = false;
  _control_motor(_turret_motor_status, stop);
}

const int16_t Tank::turret_get_degrees() {
  if (!_turret_status.calibrated) {
    return -1;
  }

  int16_t turret_position =
      round(_turret_status.encoder_count / TURRET_GEAR_RATIO);
  int16_t normalized_turret_position = normalize_angle(turret_position);

  return normalized_turret_position;
}

void Tank::motor_stall_detection_enable() {
  _motor_stall_detection_enabled = true;
}

void Tank::motor_stall_detection_disable() {
  _motor_stall_detection_enabled = false;
}

const bool Tank::turret_has_been_calibrated() {
  return _turret_status.calibrated;
}

const int16_t Tank::normalize_angle(const int16_t degrees) {
  return degrees < 0 ? (degrees + 1 % 360) + 360 - 1 : degrees % 360;
}
// end public functions

// begin private functions
void Tank::_turret_left() {
  _control_motor(_turret_motor_status, reverse);
}

void Tank::_turret_right() { _control_motor(_turret_motor_status, forward); }

// this function is called from loop() and determines whether anything related
// to the motors should be updated
void Tank::_update_motors(const uint32_t current_millis) {
  uint8_t left_motor_control_code = _determine_motor_control_code(
      current_millis, CONTROL_CODE_LEFT_MOTOR_FORWARD,
      CONTROL_CODE_LEFT_MOTOR_REVERSE, _left_motor_status,
      DRIVE_MOTOR_STALL_DETECTION_MILLIS);
  uint8_t right_motor_control_code = _determine_motor_control_code(
      current_millis, CONTROL_CODE_RIGHT_MOTOR_FORWARD,
      CONTROL_CODE_RIGHT_MOTOR_REVERSE, _right_motor_status,
      DRIVE_MOTOR_STALL_DETECTION_MILLIS);
  uint8_t turret_motor_control_code = _determine_motor_control_code(
      current_millis, CONTROL_CODE_TURRET_MOTOR_FORWARD,
      CONTROL_CODE_TURRET_MOTOR_REVERSE, _turret_motor_status,
      DRIVE_MOTOR_STALL_DETECTION_MILLIS);

  uint8_t new_motor_control_code = left_motor_control_code |
                                   right_motor_control_code |
                                   turret_motor_control_code;

  if (new_motor_control_code != _current_motor_control_code) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.print(F("writing new control_code "));
    Serial.println(new_motor_control_code);
    Serial.print(F("current millis: "));
    Serial.println(current_millis);
#endif
    _current_motor_control_code = new_motor_control_code;
    _write_motor_control_code(_current_motor_control_code);
  }

  uint8_t motor_speed = 0;
  if (left_motor_control_code == 0 && right_motor_control_code == 0) {
    motor_speed = 0;
  } else {
    motor_speed = _requested_speed;
  }

  if (motor_speed != _current_speed) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.print(F("writing to MOTOR_PWM_PIN: "));
    Serial.println(motor_speed);
#endif
    analogWrite(MOTOR_PWM_PIN, motor_speed);
    _current_speed = motor_speed;
  }
}

// incorporate delay logic and return the appropriate control_code for the motor
uint8_t Tank::_determine_motor_control_code(
    const uint32_t current_millis, const uint8_t forward_code,
    const uint8_t reverse_code, MotorStatus& motor_status,
    uint32_t motor_stall_detection_millis) {
  if (_motor_stall_detection_enabled) {
    // if a stall is active, don't update motors
    if (_motor_stall_detection_activated) {
      return 0;
    }
    if (motor_status.direction != stop &&
        motor_status.direction == motor_status.requested_direction &&
        motor_status.direction_change_request_millis +
                motor_stall_detection_millis <
            current_millis &&
        motor_status.last_encoder_millis + motor_stall_detection_millis <
            current_millis) {
      // TODO: remove this debugging once stall detection is proven to work
      // correctly
      Serial.print("here motor stall detected: ");
      Serial.println(current_millis);
      Serial.print("direction_change_request_millis: ");
      Serial.println(motor_status.direction_change_request_millis);
      Serial.print("last_encoder_millis: ");
      Serial.println(motor_status.last_encoder_millis);
      Serial.print("motor_stall_detection_millis: ");
      Serial.println(motor_stall_detection_millis);
      _motor_stall_detected();
      return 0;
    }
  }

  if (motor_status.direction_change_requested) {
    // if it is desired that the motor be traveling in the opposite direction
    // and MOTOR_CHANGE_DIRECTION_DELAY_MILLIS has lapsed then we change motor
    // direction
    if (current_millis > motor_status.direction_change_request_millis +
                             MOTOR_CHANGE_DIRECTION_DELAY_MILLIS) {
      motor_status.direction = motor_status.requested_direction;
      motor_status.direction_change_requested = false;
      if (motor_status.direction != stop) {
        motor_status.last_direction = motor_status.direction;
      }
      // otherwise, control code is set to zero for this motor. the motor should
      // stop before spinning the other direction.
    } else {
      return 0;
    }
  }

  if (motor_status.direction == forward) {
    return forward_code;
  } else if (motor_status.direction == reverse) {
    return reverse_code;
  } else {
    return 0;
  }
}

// update motor status based on requested direction
void Tank::_control_motor(MotorStatus& status, const MotorDirection direction) {
  status.requested_direction = direction;

  if (direction == stop) {
    status.direction = stop;
    // if the desired motor direction is not the current direction, we set the
    // direction_change_requested flag and set the timer
  } else if (status.requested_direction != status.direction &&
             !status.direction_change_requested) {
    status.direction_change_requested = true;
    status.direction_change_request_millis = millis();
  }
}

void Tank::_write_motor_control_code(const unsigned char& control_code) {
#ifdef MOTORS_ENABLED
#ifdef TANK_DEBUG_OUTPUT
  Serial.print(F("Writing motor control code: "));
  Serial.println(control_code, BIN);
#endif

  if (_tank_is_active() || control_code == 0) {
    digitalWrite(SHIFT_CLEAR_PIN, LOW);
    shiftOut(SHIFT_DATA_PIN, SHIFT_CLOCK_PIN, MSBFIRST, control_code);
    digitalWrite(SHIFT_CLEAR_PIN, HIGH);
  }
#else
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("MOTORS_ENABLED is not defined. Not moving."));
#endif
#endif
}

bool Tank::_tank_is_active() {
  return !_paused && _battle_status.status != _dead;
}

void Tank::_process_interrupt_flags(const uint32_t current_millis) {
  _process_encoder_flags(current_millis);
  _process_bump_flags(current_millis);
  _process_ir_flags();
}

void Tank::_process_encoder_flags(const uint32_t current_millis) {
  if (_turret_encoder_interrupt_flag) {
    _turret_encoder_interrupt_flag = false;

    Serial.print("turret encoder interrupt: ");
    Serial.println(current_millis);

    if (_turret_motor_status.last_encoder_millis +
            MOTOR_ENCODER_DISCARD_MILLIS <
        current_millis) {
      _turret_motor_status.last_encoder_millis = current_millis;

      if (_turret_motor_status.last_direction == forward) {
        _turret_status.encoder_count++;
      } else if (_turret_motor_status.last_direction == reverse) {
        _turret_status.encoder_count--;
      }
      _check_turret_target();
#ifdef TANK_DEBUG_OUTPUT
      if (_turret_status.encoder_count % 10 == 0) {
        //Serial.print(F("turret encoder_count: "));
        //Serial.println(_turret_status.encoder_count);
      }
#endif
    } else {
#ifdef TANK_DEBUG_OUTPUT
//      Serial.println(F("discarding turret motor encoder interrupt"));
#endif
    }
  }

  if (_turret_calibration_interrupt_flag) {
    _turret_calibration_interrupt_flag = false;
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("turret calibration interrupt"));
#endif
    // when the turret passes the calibration point (the 0 degree point), we
    // reset the encoder_count variable. since we track the traversal distance
    // to a target using a target_encoder_count, if there is an active turret
    // target then we have to account for the difference when we set the
    // encoder_count variable back to 0
    if (_turret_status.target_encoder_count != 0) {
      int16_t encoder_difference = abs(_turret_status.target_encoder_count -
                                       _turret_status.encoder_count);
      if (_turret_status.target_direction == left) {
        _turret_status.target_encoder_count = -encoder_difference;
      } else if (_turret_status.target_direction == right) {
        _turret_status.target_encoder_count = +encoder_difference;
      }
#ifdef TANK_DEBUG_OUTPUT
      Serial.print(F("new target encoder count: "));
      Serial.println(_turret_status.target_encoder_count);
#endif
    }

    turret_set_calibrated();
  }

  if (_left_wheel_encoder_interrupt_flag) {
#ifdef TANK_DEBUG_OUTPUT
    //Serial.print(F("left wheel encoder interrupt "));
    //Serial.println(current_millis);
#endif
    _left_wheel_encoder_interrupt_flag = false;

    if (_left_motor_status.last_encoder_millis + MOTOR_ENCODER_DISCARD_MILLIS <
        current_millis) {
      _left_motor_status.last_encoder_millis = current_millis;
      if (_left_motor_status.direction == forward) {
        _tank_status.wheel_encoder_count_left++;
      } else if (_left_motor_status.direction == reverse) {
        _tank_status.wheel_encoder_count_left--;
      }
      _check_drive_targets();
    } else {
#ifdef TANK_DEBUG_OUTPUT
      //Serial.print(F("discarding left wheel encoder interrupt"));
#endif
    }
  }

  if (_right_wheel_encoder_interrupt_flag) {
#ifdef TANK_DEBUG_OUTPUT
    //Serial.print(F("right wheel encoder interrupt "));
    //Serial.println(current_millis);
#endif
    _right_wheel_encoder_interrupt_flag = false;

    if (_right_motor_status.last_encoder_millis + MOTOR_ENCODER_DISCARD_MILLIS <
        current_millis) {
      _right_motor_status.last_encoder_millis = current_millis;
      if (_right_motor_status.direction == forward) {
        _tank_status.wheel_encoder_count_right++;
      } else if (_right_motor_status.direction == reverse) {
        _tank_status.wheel_encoder_count_right--;
      }
      _check_drive_targets();
    } else {
#ifdef TANK_DEBUG_OUTPUT
    //  Serial.print(F("discarding right wheel encoder interrupt"));
#endif
    }
  }
}

void Tank::_process_bump_flags(const uint32_t current_millis) {
  if (_bump_front_interrupt_flag != _bump_status.bump_front) {
    _bump_status.bump_front = _bump_front_interrupt_flag;
#ifdef TANK_DEBUG_OUTPUT
    Serial.print(F("Bump front status: "));
    Serial.println(_bump_front_interrupt_flag);
#endif
    if (_bump_front_callback) {
      bool bump_front = _bump_front_interrupt_flag == FALLING ? true : false;
      _bump_front_callback(bump_front);
    }
  }

  if (_bump_rear_interrupt_flag != _bump_status.bump_rear) {
    _bump_status.bump_rear = _bump_rear_interrupt_flag;
#ifdef TANK_DEBUG_OUTPUT
    Serial.print(F("Bump rear status: "));
    Serial.println(_bump_rear_interrupt_flag);
#endif
    if (_bump_rear_callback) {
      bool bump_rear = _bump_rear_interrupt_flag == FALLING ? true : false;
      _bump_rear_callback(bump_rear);
    }
  }
}

void Tank::_process_ir_flags() {
  if (_ir_command_received) {
    _ir_command_received = false;
    _ir_status.last_command = _ir_command;
#ifdef TANK_DEBUG_OUTPUT
    Serial.print(F("IR command received: "));
    Serial.println(_ir_status.last_command);
#endif

    if (_ir_status.last_command == IR_CODE_ASTERISK) {
      _maybe_register_hit();
    }

    if (_ir_status.last_command == IR_CODE_POUND) {
      _pause_unpause();
    }

    if (_ir_status.last_command == IR_CODE_OK) {
      if (_motor_stall_detection_activated) {
#ifdef TANK_DEBUG_OUTPUT
        Serial.println("Clearing motor stall status");
#endif
        _motor_stall_detection_activated = false;
        _reset_leds();
      }

      if (_battle_status.status == _dead) {
        initialize_battle_status();
      }
    }

    if (_ir_status.ir_command_callback) {
      _ir_status.ir_command_callback(_ir_status.last_command);
    }
  }
}

// note that this function does not reset drive target distance/degrees
// variables. whereas public drive functions do reset these variables.
void Tank::_drive(const MotorDirection left_direction,
                  const MotorDirection right_direction, const uint8_t speed) {
  _requested_speed = speed;
  _control_motor(_left_motor_status, left_direction);
  _control_motor(_right_motor_status, right_direction);
}

void Tank::_drive_stop() { _drive(stop, stop, 0); }

void Tank::_check_drive_targets() {
  _check_drive_distance_target();
  _check_drive_turn_target();
}

void Tank::_check_drive_distance_target() {
  // check if we have a drive target
  if (_tank_status.drive_target_distance != 0) {
    if (
        // if the target is in a forward direction, then we want the encoder
        // count to be more than the target distance
        (_tank_status.drive_target_distance > 0 &&
         (_tank_status.wheel_encoder_count_left /
                  WHEEL_ENCODER_DISTANCE_RATIO >=
              _tank_status.drive_target_distance &&
          _tank_status.wheel_encoder_count_right /
                  WHEEL_ENCODER_DISTANCE_RATIO >=
              _tank_status.drive_target_distance)) ||
        // if the target is in a reverse direction, then we want the encoder
        // count to be LESS than the target distance (because the encoder count
        // goes in reverse when the wheel direction is in reverse)
        (_tank_status.drive_target_distance < 0 &&
         (_tank_status.wheel_encoder_count_left /
                  WHEEL_ENCODER_DISTANCE_RATIO <=
              _tank_status.drive_target_distance &&
          _tank_status.wheel_encoder_count_right /
                  WHEEL_ENCODER_DISTANCE_RATIO <=
              _tank_status.drive_target_distance))) {
#ifdef TANK_DEBUG_OUTPUT
      Serial.println(F("Drive distance target reached"));
#endif
      _tank_status.drive_target_distance_reached = true;
      _drive_stop();
      if (_drive_target_callback) {
        _drive_target_callback();
      }
      _drive_target_callback = NULL;
    }
  }
}

void Tank::_check_drive_turn_target() {
  // check if there exists a drive turn (degrees) target
  if (_tank_status.drive_target_degrees != -1) {
    if (
        // if target degrees are less than zero, we are turning left.
        (_tank_status.drive_target_degrees < 0 &&
         _tank_status.wheel_encoder_count_left -
                 _tank_status.wheel_encoder_count_right <
             _tank_status.drive_target_degrees * WHEEL_ENCODER_TURN_RATIO) ||
        (_tank_status.drive_target_degrees > 0 &&
         _tank_status.wheel_encoder_count_left -
                 _tank_status.wheel_encoder_count_right >
             _tank_status.drive_target_degrees * WHEEL_ENCODER_TURN_RATIO)) {
#ifdef TANK_DEBUG_OUTPUT
      Serial.println(F("Drive degrees target reached"));
#endif
      _tank_status.drive_target_degrees_reached = true;
      _drive_stop();
      if (_drive_target_callback) {
        _drive_target_callback();
      }
      _drive_target_callback = NULL;
    }
  }
}

void Tank::_check_turret_target() {
  if (_turret_status.has_target) {
    if (_turret_status.target_direction == left &&
        _turret_status.encoder_count <= _turret_status.target_encoder_count) {
      _turret_target_reached();
    } else if (_turret_status.target_direction == right &&
               _turret_status.encoder_count >=
                   _turret_status.target_encoder_count) {
      _turret_target_reached();
    }
  }
}

void Tank::_turret_target_reached() {
  turret_stop();
  if (_turret_status.target_callback) {
    _turret_status.target_callback();
  }
  _turret_status.target_callback = NULL;
}

void Tank::_motor_stall_detected() {
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("Stall detected"));
#endif
  _motor_stall_detection_activated = true;
  _tank_led.off(0);
  _tank_led.blink(1);
  _tank_led.blink(2);
}

void Tank::_maybe_register_hit() {
  if (_tank_is_active()) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("Tank not active. Discarding hit."));
#endif
    return;
  }

  if (_battle_status.last_hit_millis + INVINCIBILITY_MILLIS > millis()) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("Shot too soon after last hit. Discarding hit."));
#endif
    return;
  }

  _battle_status.hit_count += 1;

  if (_battle_status.hit_count == 4) {
    _battle_over();
  } else {
    _battle_status.last_hit_millis = millis();
    if (_hit_callback) {
      _hit_callback(_battle_status.hit_count);
    }
#ifdef SOUND_ENABLED
    tone(SPEAKER_PIN, 600, 750);
#endif
    _set_leds_to_hit_count();
  }
}

void Tank::_battle_over() {
#ifdef TANK_DEBUG_OUTPUT
  Serial.println(F("You have died."));
#endif
  _battle_status.status = _dead;

#ifdef SOUND_ENABLED
  tone(SPEAKER_PIN, 220, 2000);
#endif

  _tank_led.blink(0);
  _tank_led.blink(1);
  _tank_led.blink(2);
}

void Tank::_set_leds_to_hit_count() {
#ifdef TANK_DEBUG_OUTPUT
  Serial.print(F("Setting leds to hit count "));
  Serial.println(_battle_status.hit_count);
#endif
  _tank_led.all_off();
  switch (_battle_status.hit_count) {
    case 0:
      _tank_led.all_off();
      break;
    case 1:
      _tank_led.on(0);
      break;
    case 2:
      _tank_led.on(0);
      _tank_led.on(1);
      break;
    case 3:
      _tank_led.on(0);
      _tank_led.on(1);
      _tank_led.on(2);
  }
}

void Tank::_pause_unpause() {
  if (_paused) {
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("Unpausing"));
#endif
    _paused = false;
    _reset_leds();
  } else {
#ifdef TANK_DEBUG_OUTPUT
    Serial.println(F("pausing"));
#endif
    _drive_stop();
    turret_stop();
    _update_motors(millis());
    _paused = true;
    _tank_led.all_off();
    _tank_led.blink(0);
    _ir_status.last_command = NULL;
    while (_ir_status.last_command != IR_CODE_POUND) {
      loop();
    }
  }
}

void Tank::_reset_leds() {
  _tank_led.all_off();

  if (_battle_status.status == _active) {
    _set_leds_to_hit_count();
  }
}
