#include <Arduino.h>
#include "arm.h"
arm::Planner planner;
uint32_t lastTick;
void setup() {
    Serial.begin(115200);
    pinMode(2,INPUT_PULLUP); // hold
    pinMode(3,INPUT_PULLUP); // record
    pinMode(4,INPUT_PULLUP); // replay first waypoint
}
void loop() {
    uint32_t now=millis();
    if (now-lastTick < 20) return;
    lastTick=now;
    static bool recording=false;
    bool record=digitalRead(3)==LOW;
    if (record && !recording) planner.save();
    recording=record;
    if (digitalRead(2)==LOW) planner.hold();
    else if (digitalRead(4)==LOW) planner.replay(0,now);
    else planner.command({analogRead(A0)*36.0/1023-18,analogRead(A1)*18.0/1023,
                          1+analogRead(A2)*20.0/1023},now);
    planner.tick(now);
    Serial.print(planner.pose.yaw); Serial.print(',');
    Serial.print(planner.pose.shoulder); Serial.print(',');
    Serial.print(planner.pose.flex); Serial.print(',');
    Serial.println(planner.stopped);
}
