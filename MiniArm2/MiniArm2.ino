#include <FastLED.h> // Import library
#include <EEPROM.h>
#include <Servo.h>
#include "tone.h"

#define EEPROM_START_FLAG "HIWONDER"
#define EEPROM_ACTION_NUM_ADDR 16u   /* Number of actions stored in the action group */
#define EEPROM_ACTION_START_ADDR 32u /* Start address of the action group */
#define EEPROM_ACTION_UNIT_LENGTH 6u /* Byte length of a single action in the action group */

#define EEPROM_SERVO_OFFSET_START_ADDR 0u
#define EEPROM_SERVO_OFFSET_DATA_ADDR 16u
#define EEPROM_SERVO_OFFSET_LEN 6u

const static uint16_t DOC5[] = { TONE_C5 };
const static uint16_t DOC6[] = { TONE_C6 };
const static uint16_t DO_RE_MI[3] = { TONE_C5, TONE_D5, TONE_E5 };
const static uint16_t MI_RE_DO[3] = { TONE_E5, TONE_D5, TONE_C5 };
const static uint16_t MI_RE_MI_RE[4] = { TONE_C7, TONE_C6, TONE_C7, TONE_C6 };

const static uint8_t keyPins[2] = { 8, 9 };
const static uint8_t servoPins[6] = { 7, 6, 5, 4, 3, 2 };
const static uint8_t buzzerPin = 11;
const static uint8_t rgbPin = 13;
typedef enum {
  MODE_KNOB,
  MODE_APP,
  MODE_ACTIONGROUP,
  MODE_EXTENDED,
} UhandMode;

static CRGB rgbs[1];
static uint8_t eeprom_read_buf[16];
static bool learning = false;

static UhandMode g_mode = MODE_KNOB;                          /* mode, 0 -> panel, 1 -> app */
static uint8_t knob_angles[6] = { 90, 90, 90, 90, 90, 90 };   /* Angle values from knobs */
static uint8_t app_angles[6] = { 90, 90, 90, 90, 90, 90 };    /* Angle values received from app */
static uint8_t action_angles[6] = { 90, 90, 90, 90, 90, 90 }; /* Angle values from action group */
static uint8_t extended_func_angles[6] = { 90, 90, 90, 90, 90, 90 }; /* Angle values used by custom examples */
// S1 (claw) uses near-full range for maximum open/close travel.
const uint8_t limt_angles[6][2] = {{0,180},{0,180},{0,180},{25,180},{0,180},{0,180}}; /* Joint angle limits */
// Per-knob ADC calibration range. Tune S1 if needed.
const uint16_t knob_adc_min[6] = {350, 0, 0, 0, 0, 0};
const uint16_t knob_adc_max[6] = {760, 1023, 1023, 1023, 1023, 1023};

static int8_t servo_offset[6] = { 0 , 0 , 0 , 0 , 0 , 0 };
static float servo_angles[6] = { 90, 90, 90, 90, 90, 90 };  /* Actual servo control angle values */
static uint8_t action_group[80][6];

static uint16_t action_index;
static uint8_t action_group_running_step = 0;

static uint16_t tune_num = 0;
static uint32_t tune_beat = 10;
static uint16_t *tune;

Servo servos[6];

static void knob_update(void);   /* Knob reading update */
static void key_scan(void);      /* Key scan */
static void servo_control(void); /* Servo control */
void play_tune(uint16_t *p, uint32_t beat, uint16_t len);
void tune_task(void);
void action_group_task(void);
void recv_handler(void);
void servos_middle(void); // Middle-position task

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  // Set serial port read timeout
  Serial.setTimeout(500);
  pinMode(keyPins[0], INPUT_PULLUP);
  pinMode(keyPins[1], INPUT_PULLUP);
  pinMode(buzzerPin, OUTPUT);
  // Bind servo IO pins
  for (int i = 0; i < 6; ++i) {
    servos[i].attach(servoPins[i]);
  }

  // Show white LED
  FastLED.addLeds<WS2812, rgbPin, GRB>(rgbs, 1);
  rgbs[0] = CRGB(100 , 100 , 100);
  FastLED.show();
  // Beep once
  tone(buzzerPin, 1000);
  delay(100);
  noTone(buzzerPin);

  // Middle-position task
  servos_middle();
  // Show blue LED
  FastLED.clear();
  rgbs[0].g = 250;
  FastLED.show();
  delay(2000);

  Serial.println("Start...");
}

void loop() {
  // Buzzer task
  tune_task();
  // Key scanning and action handling
  key_scan();
  // Knob reading update
  knob_update();
  // Servo control
  servo_control();
  // Action group task
  action_group_task();
  // Receive handler
  recv_handler();
}

#define LONG_PRESS 200

void servos_middle(void)
{
  // Read offset angles
  for (int i = 0; i < 16; ++i) {
    eeprom_read_buf[i] = EEPROM.read(EEPROM_SERVO_OFFSET_START_ADDR + i);
  }
  if (strcmp(eeprom_read_buf, EEPROM_START_FLAG) == 0) {
    // Serial.println("EEPROM read");
    memset(eeprom_read_buf,  0 , sizeof(eeprom_read_buf));
    for (int i = 0; i < 6; ++i) {
      eeprom_read_buf[i] = EEPROM.read(EEPROM_SERVO_OFFSET_DATA_ADDR + i);
    }
    memcpy(servo_offset , eeprom_read_buf , 6);
    for(int i = 0 ; i < 6 ; i++)  // Print loaded offsets
    {
      Serial.print(servo_offset[i]);
      Serial.print(" ");
    }
    Serial.println("");
  }

  int16_t set_angles = 0;
  // Set servos to middle position
  for (int i = 0; i < 5; ++i) {
    set_angles = 90 + servo_offset[i];
    set_angles = set_angles < limt_angles[i][0] ? limt_angles[i][0] : set_angles;
    set_angles = set_angles > limt_angles[i][1] ? limt_angles[i][1] : set_angles;
    servos[i].write(i == 0 || i == 5 ? 180 - set_angles : set_angles);
  }

  uint16_t step = 0 , i = 0 , count[2] = {0,0};
  // Loop check: exit middle-position task if both keys are held for 1s
  while(true)
  {
    for(i = 0 ; i < 2 ; i++)
    {
      if(!digitalRead(keyPins[i]))
        count[i] = count[i] > 500 ? 500 : count[i]+1;
      else
        count[i] = 0;
    }
    switch(step)
    {
      case 0: // Get key values
        if(count[0] > LONG_PRESS && count[1] > LONG_PRESS-50)
        {
          // Calculate offset
          for(i = 0; i < 6 ; i++){
            servo_offset[i] = knob_angles[i] - 90 + servo_offset[i];
          }
          for (int j = 0; j < strlen(EEPROM_START_FLAG) + 1; ++j) { /* Storage initialized flag */
            EEPROM.write(EEPROM_SERVO_OFFSET_START_ADDR + j, EEPROM_START_FLAG[j]);
          }
          memcpy(eeprom_read_buf , (uint8_t*)servo_offset , 6);
          // memset(eeprom_read_buf , 0 , sizeof(eeprom_read_buf)); // Clear offset
          for (int k = 0; k < 6; ++k) {// Save offset
            EEPROM.write(EEPROM_SERVO_OFFSET_DATA_ADDR + k, eeprom_read_buf[k]);
          }
          return;

        }else if(count[0] > LONG_PRESS) // Long-press K1 only to enter offset adjustment
        {
          step = 1;
          FastLED.clear(); // Green
          rgbs[0].g = 100;
          FastLED.show();
        }
        break;

      case 1: // Adjust offset
        knob_update(); // Knob reading update
        servo_control(); // Servo control
        if(count[1] > LONG_PRESS) // Exit adjustment mode
        {
          FastLED.clear(); // White
          rgbs[0].r = 100;
          rgbs[0].g = 100;
          rgbs[0].b = 100;
          FastLED.show();
          step = 0;
        }
        break;

      default:
        step = 0;
        break;
    }
    delay(10);
  }
}
static UhandMode g_mode_old = MODE_KNOB;
void recv_handler(void) {
  
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('$');
    switch (cmd[0]) {
      case 'A':
        app_angles[0] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'B':
        app_angles[1] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'C':
        app_angles[2] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'D':
        app_angles[3] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'E':
        app_angles[4] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'F':
        app_angles[5] = atoi(cmd.c_str() + 1);
        g_mode = MODE_APP;
        break;
      case 'G':
        g_mode = MODE_APP;
        rgbs[0].r = atoi(cmd.c_str() + 1);
        break;
      case 'H':
        g_mode = MODE_APP;
        rgbs[0].g = atoi(cmd.c_str() + 1);
        break;
      case 'I':
        g_mode = MODE_APP;
        rgbs[0].b = atoi(cmd.c_str() + 1);
        break;
      case 'J':
        g_mode = MODE_APP;
        FastLED.show();
        break;
      case 'Z':
        {
          g_mode = MODE_APP;
          if (cmd[1] == '1') {
            play_tune(DOC6, 10000u, 1u);
          }
          if (cmd[1] == '0') {
            play_tune(DOC6, 1u, 0u);
          }
          break;
        }
      default:
        break;
    }
  }
  if ((g_mode_old != MODE_APP)&&(g_mode == MODE_APP)) {
    rgbs[0].r = 0;
    rgbs[0].g = 0;
    rgbs[0].b = 255;
    FastLED.show();
  }
  g_mode_old = g_mode;
}

void knob_update(void) { /* Knob reading update */
  static uint32_t last_tick = 0;
  static float values[6];
  static float range = 0;
  static float normalized = 0;
  static float adc_span = 0;
  float angle = 0;
  if (millis() - last_tick < 10) {
    return;
  }
  last_tick = millis();
  values[0] = values[0] * 0.7 + analogRead(A0) * 0.3;
  values[1] = values[1] * 0.7 + analogRead(A1) * 0.3;
  values[2] = values[2] * 0.7 + analogRead(A2) * 0.3;
  values[3] = values[3] * 0.7 + analogRead(A3) * 0.3;
  values[4] = values[4] * 0.7 + analogRead(A4) * 0.3;
  values[5] = values[5] * 0.7 + analogRead(A5) * 0.3;
  for (int i = 0; i < 6; ++i) {
    // Reverse knob direction and map calibrated knob travel to each joint range.
    adc_span = knob_adc_max[i] - knob_adc_min[i];
    if (adc_span < 1) {
      adc_span = 1;
    }
    normalized = (values[i] - knob_adc_min[i]) / adc_span;
    normalized = normalized < 0 ? 0 : (normalized > 1 ? 1 : normalized);
    range = limt_angles[i][1] - limt_angles[i][0];
    angle = limt_angles[i][0] + (1.0 - normalized) * range;
    angle = angle < limt_angles[i][0] ? limt_angles[i][0] : angle;
    angle = angle > limt_angles[i][1] ? limt_angles[i][1] : angle;
    if (fabs(angle - knob_angles[i]) > 5 && g_mode != MODE_KNOB) { /* Return to knob control mode when knob movement exceeds threshold (possibly in app mode) */
      g_mode = MODE_KNOB;
      action_group_running_step = 0;
      rgbs[0].r = 0;
      rgbs[0].g = 255;
      rgbs[0].b = 0;
      FastLED.show();
    }
    if (g_mode == MODE_KNOB) {
      knob_angles[i] = angle;
    }
  }
}



void servo_control(void) {
  static uint32_t last_tick = 0;
  static uint8_t tmp_angles = 0;
  static int16_t set_angles = 0;
  if (millis() - last_tick < 20) {
    return;
  }
  last_tick = millis();
  for (int i = 0; i < 5; ++i) {
    if (g_mode == MODE_APP) {
      tmp_angles = app_angles[i];
    } else if (g_mode == MODE_KNOB) {
      tmp_angles = knob_angles[i];      
    } else if (g_mode == MODE_EXTENDED) {
      tmp_angles = extended_func_angles[i];
    } else{
      tmp_angles = action_angles[i];
    }

    if(servo_angles[i] > tmp_angles)
    {
      servo_angles[i] = servo_angles[i] * 0.9 + tmp_angles * 0.1;
      if(servo_angles[i] < tmp_angles)
        servo_angles[i] = tmp_angles;
    }else if(servo_angles[i] < tmp_angles)
    {
      servo_angles[i] = servo_angles[i] * 0.9 + (tmp_angles * 0.1 + 1);
      if(servo_angles[i] > tmp_angles)
        servo_angles[i] = tmp_angles;
    }

    set_angles = servo_angles[i] + servo_offset[i];

    set_angles = set_angles < limt_angles[i][0] ? limt_angles[i][0] : set_angles;
    set_angles = set_angles > limt_angles[i][1] ? limt_angles[i][1] : set_angles;
    // Serial.print(servo_angles[i]);
    // Serial.print(" ");
    // Serial.print(set_angles);
    // Serial.print("|");
    servos[i].write(i == 0 || i == 5 ? 180 - set_angles : set_angles);
  }
  // Serial.println("");
}

void tune_task(void) {
  static uint32_t l_tune_beat = 0;
  static uint32_t last_tick = 0;
  // If timer interval has not elapsed and beep count is unchanged
  if (millis() - last_tick < l_tune_beat && tune_beat == l_tune_beat) {
    return;
  }
  l_tune_beat = tune_beat;
  last_tick = millis();
  if (tune_num > 0) {
    tune_num -= 1;
    tone(buzzerPin, *tune++);
  } else {
    noTone(buzzerPin);
    tune_beat = 10;
    l_tune_beat = 10;
  }
}

void play_tune(uint16_t *p, uint32_t beat, uint16_t len) {
  tune = p;
  tune_beat = beat;
  tune_num = len;
}

void action_group_task(void) {
  static uint32_t last_tick = 0;
  static uint32_t tick_wait = 50;
  static uint16_t action_num = 0;
  static uint16_t action_index = 0;

  if (millis() - last_tick < tick_wait) {
    return;
  }
  last_tick = millis();
  switch (action_group_running_step) {
    case 0:
      break;
    case 1:
    case 2:
      {
        g_mode = MODE_ACTIONGROUP;
        action_index = 0;
        action_num = 0;
        for (int i = 0; i < 16; ++i) {
          eeprom_read_buf[i] = EEPROM.read(i);
          // Serial.print(eeprom_read_buf[i]);
          // Serial.print(" ");
        }
        // Serial.println("");
        if (strcmp(eeprom_read_buf, EEPROM_START_FLAG) == 0) {
          action_num = EEPROM.read(EEPROM_ACTION_NUM_ADDR);
          if (action_num > 0) {
            tick_wait = 1000;
            action_index = 0;
            if (action_group_running_step == 1) {
              action_group_running_step = 3;
            }
            if (action_group_running_step == 2) {
              action_group_running_step = 4;
            }
          } else {
            action_group_running_step = 0;
          }
        } else {
          action_group_running_step = 0;
        }
        break;
      }
    case 3:
    case 4:
    case 5:
      {
        memset(eeprom_read_buf, 0, 16);
        for (int i = 0; i < EEPROM_ACTION_UNIT_LENGTH; ++i) {
          eeprom_read_buf[i] = EEPROM.read(EEPROM_ACTION_START_ADDR + EEPROM_ACTION_UNIT_LENGTH * action_index + i);
        }
        for (int i = 0; i < 6; ++i) {
          action_angles[i] = eeprom_read_buf[i];
        }
        action_index += 1;
        if (action_index >= action_num) {
          if (action_group_running_step == 4) {
            action_group_running_step = 4;
            action_index = 0;
          } else {
            action_group_running_step = 6;
          }
        }
        break;
      }
    case 6:
      action_group_running_step = 0;
      tick_wait = 50;
      rgbs[0].r = 0;
      rgbs[0].g = 255;
      rgbs[0].b = 0;
      FastLED.show();
      break;
    default:
      break;
  }
}

void key_scan(void) { /* Key scan */
  static uint16_t last_io_data[2];
  static bool keys_state[2];
  static uint8_t key_step[2];
  static uint32_t pressed_tick[2];
  static uint32_t last_tick = 0;
  if (millis() - last_tick < 20) {
    return;
  }
  last_tick = millis();
  for (int i = 0; i < 2; ++i) {
    uint16_t io = digitalRead(keyPins[i]);
    if (last_io_data[i] == io) {
      bool state = io == LOW ? true : false;
      switch (key_step[i]) {
        case 0:
          { /* Normal released state */
            if (state) {
              key_step[i] = 1;
              pressed_tick[i] = last_tick;
            }
            break;
          }
        case 1:
          {
            if (!state) {
              key_step[i] = 0;
              if (i == 0)  // K1
              {
                if (learning) { /* Add new action */
                  memcpy(&action_group[action_index++], knob_angles, 6);
                  play_tune(DOC5, 100, 1);
                } else { /* Stop action group execution */
                  if (action_group_running_step != 0) {
                    action_group_running_step = 0;
                    play_tune(DOC6, 800, 1);
                    rgbs[0].r = 0;
                    rgbs[0].g = 255;
                    rgbs[0].b = 0;
                    FastLED.show();
                  }
                }
              }
              if (i == 1)  // K2
              {
                if (!learning) { /* Run action group once */
                  if (action_group_running_step == 0) {
                    action_group_running_step = 1;
                    play_tune(DOC6, 100u, 1u);
                    rgbs[0].r = 255;
                    rgbs[0].g = 200;
                    rgbs[0].b = 0;
                    FastLED.show();
                  }
                }
              }
            } else {
              if (last_tick - pressed_tick[i] > 1000)  // If long press
              {
                key_step[i] = 2;
                if (i == 0) {
                  if (learning) {                            /* Exit action edit mode and save */
                    for (int j = 0; j < action_index; ++j) { /* Save action group to EEPROM */
                      for (int k = 0; k < 6; ++k) {
                        EEPROM.write(EEPROM_ACTION_START_ADDR + EEPROM_ACTION_UNIT_LENGTH * j + k, action_group[j][k]);
                      }
                    }
                    EEPROM.write(EEPROM_ACTION_NUM_ADDR, action_index);       /* Save number of actions in action group */
                    for (int j = 0; j < strlen(EEPROM_START_FLAG) + 1; ++j) { /* Storage initialized flag */
                      EEPROM.write(0 + j, EEPROM_START_FLAG[j]);
                    }
                    learning = false;
                    play_tune(MI_RE_DO, 150, 3);
                    rgbs[0].r = 0;
                    rgbs[0].g = 255;
                    rgbs[0].b = 0;
                    FastLED.show();
                  } else { /* Enter action edit mode */
                    if (action_group_running_step == 0) {
                      learning = true;
                      action_index = 0;
                      play_tune(DO_RE_MI, 150, 3);
                      rgbs[0].r = 255;
                      rgbs[0].g = 0;
                      rgbs[0].b = 0;
                      FastLED.show();
                    }
                  }
                }
                if (i == 1) {
                  if (learning) { /* Exit action edit mode and save */
                    learning = false;
                    play_tune(MI_RE_DO, 150, 3);
                    rgbs[0].r = 0;
                    rgbs[0].g = 255;
                    rgbs[0].b = 0;
                    FastLED.show();

                  } else {
                    if (action_group_running_step == 0) { /* Run action group in loop */
                      play_tune(DOC6, 300u, 1u);
                      rgbs[0].r = 255;
                      rgbs[0].g = 200;
                      rgbs[0].b = 0;
                      FastLED.show();
                      action_group_running_step = 2; /* Loop run */
                    }
                  }
                }
              }
            }
            break;
          }
        case 2:
          {
            if (!state) {
              key_step[i] = 0;
            }
            break;
          }
      }
      keys_state[i] = state;
    }
    last_io_data[i] = io;
  }
}
// #include <EEPROM.h>
// void setup() {
//   for (int i = 0; i < EEPROM.length(); i++) EEPROM.write(i, 0xFF);
// }
// void loop() {}