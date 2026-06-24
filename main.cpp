#include "mbed.h"

PwmOut enA(D3); 
PwmOut enB(D5); 

DigitalInOut in1(D2);
DigitalInOut in2(D4);
DigitalInOut in3(D7);
DigitalInOut in4(D8);

AnalogIn irSensorVoor(A0); 

DigitalOut trigMidden(D6);   DigitalIn echoMidden(D9);
DigitalOut trigLinks(D14);   DigitalIn echoLinks(D13);
DigitalOut trigRechts(D10);  DigitalIn echoRechts(D11);

Timer sonarTimer;

// ========================== AFSTEL VARIABELEN ==========================
const float GRADEN_PER_SECONDE = 180.0f; 
const int DRAAI_TIJD_MS = (int)((180.0f / GRADEN_PER_SECONDE) * 1000.0f);

const float DETECTIE_AFSTAND_CM = 20.0f;
const float SNELHEID_MOTOR_A = 0.40f;
const float SNELHEID_MOTOR_B = 0.40f;
const float SNELHEID_BIJSTUUR = 0.40f;

const int BIJSTUUR_DRAAI_MS = 200;
const int BIJSTUUR_WACHT_MS = 150;
const int BIJSTUUR_VRIJRIJ_MS = 400;

const int ACHTERUIT_AFGROND_MS = 1000;
const int ACHTERUIT_OBSTAKEL_MS = 1000;

const float IR_AFGROND_MIN = 3.0f;
const float IR_AFGROND_MAX = 8.0f;
const float IR_SENSOR_MAX  = 300.0f;
// ======================================================================

enum RobotState {
    STATE_VOORUIT,                   // 0
    STATE_AFGROND_ACHTERUIT,         // 1
    STATE_DRAAI_180,                 // 2
    STATE_OBSTAKEL_MIDDEN_LINKS,     // 3
    STATE_OBSTAKEL_MIDDEN_RECHTS,    // 4
    STATE_BIJSTUREN_LINKS_ACHTERUIT, // 5
    STATE_BIJSTUREN_RECHTS_ACHTERUIT,// 6
    STATE_BIJSTUREN_LINKS,           // 7
    STATE_BIJSTUREN_RECHTS,          // 8
    STATE_VRIJRIJDEN                 // 9
};

void actieStop() {
    enA.write(0.0f);
    enB.write(0.0f);
    in1 = 0; in2 = 0;
    in3 = 0; in4 = 0;
}

void actieVooruit() {
    enA.write(SNELHEID_MOTOR_A); 
    enB.write(SNELHEID_MOTOR_B); 
    in1 = 0; in2 = 1;
    in3 = 0; in4 = 1;
}

void actieAchteruit() {
    enA.write(SNELHEID_MOTOR_A); 
    enB.write(SNELHEID_MOTOR_B); 
    in1 = 1; in2 = 0;
    in3 = 1; in4 = 0;
}

void actieDraaiRechtsZacht() {
    enA.write(SNELHEID_BIJSTUUR); 
    enB.write(SNELHEID_BIJSTUUR); 
    in1 = 0; in2 = 1;
    in3 = 1; in4 = 0;
}

void actieDraaiLinksZacht() {
    enA.write(SNELHEID_BIJSTUUR); 
    enB.write(SNELHEID_BIJSTUUR); 
    in1 = 1; in2 = 0;
    in3 = 0; in4 = 1;
}

void actieDraaiLinks() {
    enA.write(SNELHEID_MOTOR_A); 
    enB.write(SNELHEID_MOTOR_B); 
    in1 = 1; in2 = 0;
    in3 = 0; in4 = 1;
}

float leesUltrasoon(DigitalOut &trig, DigitalIn &echo) {
    trig = 0; wait_us(2);
    trig = 1; wait_us(10);
    trig = 0;
    
    Timer timeout; timeout.start();
    while (echo == 0) {
        if (timeout.read_us() > 20000) return 999.0f;
    }
    
    sonarTimer.reset(); sonarTimer.start();
    while (echo == 1) {
        if (sonarTimer.read_us() > 30000) break;
    }
    sonarTimer.stop();
    return (float)sonarTimer.read_us() / 58.0f;
}

bool isAfgrond(float afstand) {
    if (afstand > IR_SENSOR_MAX) return false;
    return (afstand > IR_AFGROND_MAX || afstand < IR_AFGROND_MIN);
}

int main() {
    BufferedSerial pc(USBTX, USBRX, 9600);

    enA.period(0.02f); 
    enB.period(0.02f);
    
    in1.mode(PullDown); in1.output();
    in2.mode(PullDown); in2.output();
    in3.mode(PullDown); in3.output();
    in4.mode(PullDown); in4.output();

    RobotState huidigeState = STATE_VOORUIT;
    Timer actieTimer;

    printf("\n--- GESTART ---\n");

    while (true) {
        // --- 1. SENSOR METINGEN ---
        float voltsVoor = irSensorVoor.read() * 3.3f;
        float afstand_ir_voor = (voltsVoor > 0.3f) ? (12.27f / voltsVoor) : 99.0f;

        float us_midden = leesUltrasoon(trigMidden, echoMidden);
        float us_links  = leesUltrasoon(trigLinks, echoLinks);
        float us_rechts = leesUltrasoon(trigRechts, echoRechts);

        // --- 2. STATE MACHINE ---
        switch (huidigeState) {
            
            case STATE_VOORUIT:
                actieVooruit();

                if (isAfgrond(afstand_ir_voor)) {
                    actieStop();
                    printf("!!! AFGROND GEDETECTEERD (IR: %dcm) — achteruit en draai 180 graden !!!\n", 
                           (int)afstand_ir_voor);
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_AFGROND_ACHTERUIT;
                }
                else if (us_midden < DETECTIE_AFSTAND_CM && us_midden > 3.0f) {
                    actieStop(); actieTimer.reset(); actieTimer.start();
                    if (us_links > us_rechts) {
                        huidigeState = STATE_OBSTAKEL_MIDDEN_LINKS;
                    } else {
                        huidigeState = STATE_OBSTAKEL_MIDDEN_RECHTS;
                    }
                }
                else if (us_links < DETECTIE_AFSTAND_CM && us_links > 3.0f) {
                    actieStop(); actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_RECHTS_ACHTERUIT;
                }
                else if (us_rechts < DETECTIE_AFSTAND_CM && us_rechts > 3.0f) {
                    actieStop(); actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_LINKS_ACHTERUIT;
                }
                break;

            case STATE_AFGROND_ACHTERUIT:
                actieAchteruit();
                if (actieTimer.read_ms() >= ACHTERUIT_AFGROND_MS) {
                    actieStop(); ThisThread::sleep_for(200ms);
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_DRAAI_180;
                }
                break;

            case STATE_DRAAI_180:
                actieDraaiLinks(); 
                if (actieTimer.read_ms() >= DRAAI_TIJD_MS) {
                    actieStop(); actieTimer.stop();
                    ThisThread::sleep_for(200ms);
                    huidigeState = STATE_VOORUIT; 
                }
                break;

            case STATE_OBSTAKEL_MIDDEN_LINKS:
                actieAchteruit();
                if (actieTimer.read_ms() >= ACHTERUIT_OBSTAKEL_MS) {
                    actieStop();
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_LINKS;
                }
                break;

            case STATE_OBSTAKEL_MIDDEN_RECHTS:
                actieAchteruit();
                if (actieTimer.read_ms() >= ACHTERUIT_OBSTAKEL_MS) {
                    actieStop();
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_RECHTS;
                }
                break;

            case STATE_BIJSTUREN_LINKS_ACHTERUIT:
                actieAchteruit();
                if (actieTimer.read_ms() >= ACHTERUIT_OBSTAKEL_MS) {
                    actieStop(); 
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_LINKS;
                }
                break;

            case STATE_BIJSTUREN_RECHTS_ACHTERUIT:
                actieAchteruit();
                if (actieTimer.read_ms() >= ACHTERUIT_OBSTAKEL_MS) {
                    actieStop(); 
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_BIJSTUREN_RECHTS;
                }
                break;

            case STATE_BIJSTUREN_RECHTS: {
                int t = actieTimer.read_ms() % (BIJSTUUR_DRAAI_MS + BIJSTUUR_WACHT_MS);
                if (t < BIJSTUUR_DRAAI_MS) {
                    actieDraaiRechtsZacht();
                } else {
                    actieStop();
                }
                if (actieTimer.read_ms() >= (BIJSTUUR_DRAAI_MS + BIJSTUUR_WACHT_MS) * 3) {
                    actieStop(); 
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_VRIJRIJDEN;
                }
                break;
            }

            case STATE_BIJSTUREN_LINKS: {
                int t = actieTimer.read_ms() % (BIJSTUUR_DRAAI_MS + BIJSTUUR_WACHT_MS);
                if (t < BIJSTUUR_DRAAI_MS) {
                    actieDraaiLinksZacht();
                } else {
                    actieStop();
                }
                if (actieTimer.read_ms() >= (BIJSTUUR_DRAAI_MS + BIJSTUUR_WACHT_MS) * 3) {
                    actieStop(); 
                    actieTimer.reset(); actieTimer.start();
                    huidigeState = STATE_VRIJRIJDEN;
                }
                break;
            }

            case STATE_VRIJRIJDEN:
                actieVooruit();
                if (actieTimer.read_ms() >= BIJSTUUR_VRIJRIJ_MS) {
                    actieStop(); actieTimer.stop();
                    huidigeState = STATE_VOORUIT;
                }
                break;
        }

        // --- 3. PRINTEN ---
        printf("US_L:%2dcm | M:%2dcm | R:%2dcm | IR_V:%2dcm | State:%d\n", 
               (int)us_links, (int)us_midden, (int)us_rechts,
               (int)afstand_ir_voor, huidigeState);

        ThisThread::sleep_for(20ms);
    }
}