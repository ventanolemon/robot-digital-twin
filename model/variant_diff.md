# Различия вариантов модели

База: топология схемы v6 (24 узлов, 54 проводов, 24 символов шин).

## Цепи
| Цепь | v6 | ont |
|---|---|---|
| 5V1 | buck|r|OUT+, hcC|l|VCC, hcR|l|VCC, mpu|r|VCC, pca|b|V+·0, pca|b|V+·1, pca|b|V+·10, pca|b|V+·11, pca|b|V+·12, pca|b|V+·13, pca|b|V+·14, pca|b|V+·15, pca|b|V+·2, pca|b|V+·3, pca|b|V+·4, pca|b|V+·5, pca|b|V+·6, pca|b|V+·7, pca|b|V+·8, pca|b|V+·9, pca|l|V+, pca|l|V+ клемма +, pca|l|VCC, pca|r|V+ , pca|r|VCC , pi|t|µUSB 5V, sv0|t|V+, sv1|t|V+, sv2|t|V+, sv3|t|V+ | — |
| 5V1_CTRL | — | buck|r|OUT+, pi|t|µUSB 5V |
| 5V1_SENS | — | ads1115|x|VDD, buck_sens|x|OUT+, hcC|l|VCC, hcR|l|VCC, mlf|t|VCC, mlr|t|VCC, mpu|r|VCC, mrf|t|VCC, mrr|t|VCC, pca|l|VCC, pca|r|VCC , pot_base|x|VDD, pot_gripper|x|VDD, pot_lower|x|VDD, pot_middle|x|VDD |
| 5V1_SERVO | — | buck_servo|x|OUT+, pca|b|V+·0, pca|b|V+·1, pca|b|V+·10, pca|b|V+·11, pca|b|V+·12, pca|b|V+·13, pca|b|V+·14, pca|b|V+·15, pca|b|V+·2, pca|b|V+·3, pca|b|V+·4, pca|b|V+·5, pca|b|V+·6, pca|b|V+·7, pca|b|V+·8, pca|b|V+·9, pca|l|V+, pca|l|V+ клемма +, pca|r|V+ , sv0|t|V+, sv1|t|V+, sv2|t|V+, sv3|t|V+ |
| 5VU | drv|l|V · 5 В (G-V-S), mlf|t|VCC, mlr|t|VCC, mrf|t|VCC, mrr|t|VCC, uno|b|5V, uno|l|5V | drv|l|V · 5 В (G-V-S), uno|b|5V, uno|l|5V |
| CSI_CAM | cam|b|CSI, pi|t|CSI | cam|b|CSI, pi|t|CSI |
| ENC_FL_A | mlf|t|A, uno|r|D2 INT0 | mlf|t|A, uno|r|D2 INT0 |
| ENC_FL_B | mlf|t|B, uno|l|A0 | mlf|t|B, uno|l|A0 |
| ENC_FR_A | mrf|t|A, uno|r|D3 ~ INT1 | mrf|t|A, uno|r|D3 ~ INT1 |
| ENC_FR_B | mrf|t|B, uno|l|A1 | mrf|t|B, uno|l|A1 |
| ENC_RL_A | mlr|t|A, uno|l|A2 | mlr|t|A, uno|l|A2 |
| ENC_RL_B | mlr|t|B, uno|l|A3 | mlr|t|B, uno|l|A3 |
| ENC_RR_A | mrr|t|A, uno|r|D10 ~ SS | mrr|t|A, uno|r|D10 ~ SS |
| ENC_RR_B | mrr|t|B, uno|r|D13 SCK·LED | mrr|t|B, uno|r|D13 SCK·LED |
| FB_BASE | — | ads1115|x|AIN0, pot_base|x|WIPER |
| FB_GRIPPER | — | ads1115|x|AIN3, pot_gripper|x|WIPER |
| FB_LOWER | — | ads1115|x|AIN1, pot_lower|x|WIPER |
| FB_MIDDLE | — | ads1115|x|AIN2, pot_middle|x|WIPER |
| GND | bms|b|P−, buck|r|OUT−, buck|t|IN−, drv|l|G · GND (G-V-S), drv|l|GND лог., drv|r|Vin−, hcC|l|GND, hcR|l|GND, mlf|t|GND, mlr|t|GND, mpu|r|GND, mrf|t|GND, mrr|t|GND, pca|b|GND·0, pca|b|GND·1, pca|b|GND·10, pca|b|GND·11, pca|b|GND·12, pca|b|GND·13, pca|b|GND·14, pca|b|GND·15, pca|b|GND·2, pca|b|GND·3, pca|b|GND·4, pca|b|GND·5, pca|b|GND·6, pca|b|GND·7, pca|b|GND·8, pca|b|GND·9, pca|l|GND, pca|l|V+ клемма −, pca|r|GND , pi|l|6 · GND, sv0|t|GND, sv1|t|GND, sv2|t|GND, sv3|t|GND, uno|b|GND, uno|l|GND (1) | ads1115|x|GND, bms|b|P−, buck_sens|x|IN−, buck_sens|x|OUT−, buck_servo|x|IN−, buck_servo|x|OUT−, buck|r|OUT−, buck|t|IN−, drv|l|G · GND (G-V-S), drv|l|GND лог., drv|r|Vin−, hcC|l|GND, hcR|l|GND, mlf|t|GND, mlr|t|GND, mpu|r|GND, mrf|t|GND, mrr|t|GND, pca|b|GND·0, pca|b|GND·1, pca|b|GND·10, pca|b|GND·11, pca|b|GND·12, pca|b|GND·13, pca|b|GND·14, pca|b|GND·15, pca|b|GND·2, pca|b|GND·3, pca|b|GND·4, pca|b|GND·5, pca|b|GND·6, pca|b|GND·7, pca|b|GND·8, pca|b|GND·9, pca|l|GND, pca|l|V+ клемма −, pca|r|GND , pi|l|6 · GND, pot_base|x|GND, pot_gripper|x|GND, pot_lower|x|GND, pot_middle|x|GND, sv0|t|GND, sv1|t|GND, sv2|t|GND, sv3|t|GND, uno|b|GND, uno|l|GND (1) |
| M1N | drv|r|M1−, mlf|t|M−, mlr|t|M−, tbl|l|− вход, tbl|r|− зад, tbl|r|− перед | drv|r|M1−, mlf|t|M−, mlr|t|M−, tbl|l|− вход, tbl|r|− зад, tbl|r|− перед |
| M1P | drv|r|M1+, mlf|t|M+, mlr|t|M+, tbl|l|+ вход, tbl|r|+ зад, tbl|r|+ перед | drv|r|M1+, mlf|t|M+, mlr|t|M+, tbl|l|+ вход, tbl|r|+ зад, tbl|r|+ перед |
| M2N | drv|r|M2−, mrf|t|M−, mrr|t|M−, tbr|l|− вход, tbr|r|− зад, tbr|r|− перед | drv|r|M2−, mrf|t|M−, mrr|t|M−, tbr|l|− вход, tbr|r|− зад, tbr|r|− перед |
| M2P | drv|r|M2+, mrf|t|M+, mrr|t|M+, tbr|l|+ вход, tbr|r|+ зад, tbr|r|+ перед | drv|r|M2+, mrf|t|M+, mrr|t|M+, tbr|l|+ вход, tbr|r|+ зад, tbr|r|+ перед |
| N_pca_OE | pca|l|OE, pca|r|OE  | pca|l|OE, pca|r|OE  |
| N_pca_PWM_11 | pca|b|PWM·11, sv0|t|PWM | pca|b|PWM·11, sv0|t|PWM |
| N_pca_PWM_4 | pca|b|PWM·4, sv1|t|PWM | pca|b|PWM·4, sv1|t|PWM |
| N_pca_PWM_6 | pca|b|PWM·6, sv3|t|PWM | pca|b|PWM·6, sv3|t|PWM |
| N_pca_PWM_8 | pca|b|PWM·8, sv2|t|PWM | pca|b|PWM·8, sv2|t|PWM |
| SCL | mpu|r|SCL, pca|l|SCL, pca|r|SCL , uno|l|A5 / SCL, uno|r|SCL (=A5) | ads1115|x|SCL, mpu|r|SCL, pca|l|SCL, pca|r|SCL , uno|l|A5 / SCL, uno|r|SCL (=A5) |
| SDA | mpu|r|SDA, pca|l|SDA, pca|r|SDA , uno|l|A4 / SDA, uno|r|SDA (=A4) | ads1115|x|SDA, mpu|r|SDA, pca|l|SDA, pca|r|SDA , uno|l|A4 / SDA, uno|r|SDA (=A4) |
| SONAR_C_ECHO | hcC|l|Echo, uno|r|D9 ~ | hcC|l|Echo, uno|r|D9 ~ |
| SONAR_C_TRIG | hcC|l|Trig, uno|r|D8 | hcC|l|Trig, uno|r|D8 |
| SONAR_R_ECHO | hcR|l|Echo, uno|r|D11 ~ MOSI | hcR|l|Echo, uno|r|D11 ~ MOSI |
| UNO_D4_H2_DIR_M2 | drv|l|D4 · H2 DIR M2, uno|r|D4 | drv|l|D4 · H2 DIR M2, uno|r|D4 |
| UNO_D5_E2_PWM_M2 | drv|l|D5 · E2 PWM M2, uno|r|D5 ~ | drv|l|D5 · E2 PWM M2, uno|r|D5 ~ |
| UNO_D6_E1_PWM_M1 | drv|l|D6 · E1 PWM M1, uno|r|D6 ~ | drv|l|D6 · E1 PWM M1, uno|r|D6 ~ |
| UNO_D7_H1_DIR_M1 | drv|l|D7 · H1 DIR M1, uno|r|D7 | drv|l|D7 · H1 DIR M1, uno|r|D7 |
| USB_PI_RX | pi|b|USB3, rx|l|USB | pi|b|USB3, rx|l|USB |
| USB_PI_UNO | pi|b|USB1, uno|b|USB-B | pi|b|USB1, uno|b|USB-B |
| USB_PI_WEBCAM | pi|b|USB2, web|l|USB | pi|b|USB2, web|l|USB |
| VBATN | bat|b|−, bms|t|B− | bat|b|−, bms|t|B− |
| VBUS | bat|b|+, bms|b|P+, bms|t|B+, buck|t|IN+, drv|r|Vin+ | bat|b|+, bms|b|P+, bms|t|B+, buck_sens|x|IN+, buck_servo|x|IN+, buck|t|IN+, fuse_mot|x|A |
| VMOT_F | — | fuse_mot|x|B, sw_mot|x|A |
| VMOT_SW | — | drv|r|Vin+, sw_mot|x|B |

## Добавленные устройства (только ont)

- **buck_servo** (LM2596): IN+=VBUS, IN−=GND, OUT+=5V1_SERVO, OUT−=GND; требования: phy167
- **buck_sens** (LM2596): IN+=VBUS, IN−=GND, OUT+=5V1_SENS, OUT−=GND; требования: phy166
- **fuse_mot** (Плавкий предохранитель 5 А): A=VBUS, B=VMOT_F; требования: phy172
- **sw_mot** (Выключатель линии двигателей): A=VMOT_F, B=VMOT_SW; требования: phy170
- **ads1115** (ADS1115): VDD=5V1_SENS, GND=GND, SDA=SDA, SCL=SCL, AIN0=FB_BASE, AIN1=FB_LOWER, AIN2=FB_MIDDLE, AIN3=FB_GRIPPER; требования: phy185, phy186, phy189
- **pot_base** (Потенциометр): VDD=5V1_SENS, GND=GND, WIPER=FB_BASE; требования: phy181, phy187
- **pot_lower** (Потенциометр): VDD=5V1_SENS, GND=GND, WIPER=FB_LOWER; требования: phy182, phy187
- **pot_middle** (Потенциометр): VDD=5V1_SENS, GND=GND, WIPER=FB_MIDDLE; требования: phy183, phy187
- **pot_gripper** (Потенциометр): VDD=5V1_SENS, GND=GND, WIPER=FB_GRIPPER; требования: phy184, phy187

## Перенесённые выводы

- buck|r|OUT+: 5V1 → 5V1_CTRL
- pi|t|µUSB 5V: 5V1 → 5V1_CTRL
- pca|l|V+ клемма +: 5V1 → 5V1_SERVO
- pca|l|V+: 5V1 → 5V1_SERVO
- pca|r|V+ : 5V1 → 5V1_SERVO
- pca|b|V+·11: 5V1 → 5V1_SERVO
- pca|b|V+·4: 5V1 → 5V1_SERVO
- pca|b|V+·8: 5V1 → 5V1_SERVO
- pca|b|V+·6: 5V1 → 5V1_SERVO
- pca|l|VCC: 5V1 → 5V1_SENS
- pca|r|VCC : 5V1 → 5V1_SENS
- mpu|r|VCC: 5V1 → 5V1_SENS
- hcC|l|VCC: 5V1 → 5V1_SENS
- hcR|l|VCC: 5V1 → 5V1_SENS
- mlf|t|VCC: 5VU → 5V1_SENS
- mlr|t|VCC: 5VU → 5V1_SENS
- mrf|t|VCC: 5VU → 5V1_SENS
- mrr|t|VCC: 5VU → 5V1_SENS
- drv|r|Vin+: VBUS → VMOT_SW
- pca|b|V+·0: 5V1 → 5V1_SERVO
- pca|b|V+·1: 5V1 → 5V1_SERVO
- pca|b|V+·2: 5V1 → 5V1_SERVO
- pca|b|V+·3: 5V1 → 5V1_SERVO
- pca|b|V+·5: 5V1 → 5V1_SERVO
- pca|b|V+·7: 5V1 → 5V1_SERVO
- pca|b|V+·9: 5V1 → 5V1_SERVO
- pca|b|V+·10: 5V1 → 5V1_SERVO
- pca|b|V+·12: 5V1 → 5V1_SERVO
- pca|b|V+·13: 5V1 → 5V1_SERVO
- pca|b|V+·14: 5V1 → 5V1_SERVO
- pca|b|V+·15: 5V1 → 5V1_SERVO
- sv0|t|V+: 5V1 → 5V1_SERVO
- sv1|t|V+: 5V1 → 5V1_SERVO
- sv2|t|V+: 5V1 → 5V1_SERVO
- sv3|t|V+: 5V1 → 5V1_SERVO
