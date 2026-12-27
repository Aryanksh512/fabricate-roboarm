#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>

const char* WIFI_NAME = "RoboArm";
const char* WIFI_PASSWORD = "change me";

const float SPEED = 10;
const float TOOL_LENGTH = 187;

const int MOTOR_DIRECTION[5]  = {1, 1, 1, 1, 1};
const int LEADER_DIRECTION[6] = {1, 1, 1, 1, 1, 1};

const float MIDDLE[5] = {0, 72, -65, 0, 0};

const int CLAW_OPEN = 1500;
const int CLAW_CLOSED = 1500;

const float LOWEST[5]  = { -130,      -15,  -115,   -90, -130 };
const float HIGHEST[5] = {  130,      160,    25,    90,  130 };

const float SHOULDER_HEIGHT = 213;
const float UPPER_ARM = 195;
const float FOREARM = 165;
const float TRIGGER_TRAVEL = 15;

enum State { ASLEEP, AWAKE, COPYING, RESTARTED };
State state = ASLEEP;
String message = "Asleep. Rest the arm on its boxes, then press Wake up.";

float angle[5];
float goal[5];
float claw = 0;
float clawGoal = 0;
bool blocked = false;
bool parking = false;

float lastReading[6];
float wanted[6];
int misses = 0;
unsigned long lastMove = 0;

WebServer server(80);

const int SERVO_BOARD = 0x40;
const int LEADER_HUB  = 0x71;
const int SENSOR      = 0x36;

int readChip(int chip, int place, int howMany) {
  Wire.beginTransmission(chip);
  Wire.write(place);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(chip, howMany) != howMany) return -1;
  int answer = 0;
  for (int i = 0; i < howMany; i++) answer = answer * 256 + Wire.read();
  return answer;
}

void writeServoBoard(int place, int value) {
  Wire.beginTransmission(SERVO_BOARD);
  Wire.write(place);
  Wire.write(value);
  Wire.endTransmission();
}

void sendSignal(int channel, float microseconds) {
  int count = constrain(microseconds, 500, 2500) * 4096 / 20000 + 0.5;
  Wire.beginTransmission(SERVO_BOARD);
  Wire.write(6 + 4 * channel);
  Wire.write(0);
  Wire.write(0);
  Wire.write(count % 256);
  Wire.write(count / 256);
  Wire.endTransmission();
}

void sendJoint(int j) {
  float microsecondsPerDegree = 2000.0 / 270.0;
  sendSignal(j, 1500 + MOTOR_DIRECTION[j] * (angle[j] - MIDDLE[j]) * microsecondsPerDegree);
}

void sendClaw() {
  sendSignal(5, CLAW_OPEN + (CLAW_CLOSED - CLAW_OPEN) * claw / 100);
}

float readSensor(int number) {
  Wire.beginTransmission(LEADER_HUB);
  Wire.write(1 << number);
  if (Wire.endTransmission() != 0) return -1;
  int magnet = readChip(SENSOR, 0x0B, 1);
  if (magnet < 0 || (magnet & 0x20) == 0) return -1;
  int reading = readChip(SENSOR, 0x0C, 2);
  if (reading < 0) return -1;
  return (reading & 4095) * 360.0 / 4096;
}

bool poseIsOk() {
  float a = radians(angle[1]);
  float b = radians(angle[1] + angle[2]);
  float c = radians(angle[1] + angle[2] + angle[3]);
  float wristReach  = UPPER_ARM * cos(a) + FOREARM * cos(b);
  float wristHeight = SHOULDER_HEIGHT + UPPER_ARM * sin(a) + FOREARM * sin(b);
  float tipReach  = wristReach  + TOOL_LENGTH * cos(c);
  float tipHeight = wristHeight + TOOL_LENGTH * sin(c);
  return tipReach > 190 && tipReach < 440 && tipHeight > 15 && wristHeight > 150;
}

void moveArm() {
  float biggestStep = constrain(SPEED, 1, 20) / 50;
  if (parking) {
    bool almostHome = abs(angle[1] - MIDDLE[1]) < 5 && abs(angle[2] - MIDDLE[2]) < 5;
    goal[3] = almostHome ? MIDDLE[3] : -70;
  }
  blocked = false;
  for (int j = 0; j < 5; j++) {
    float before = angle[j];
    float step = (goal[j] - angle[j]) * 0.15;
    angle[j] += constrain(step, -biggestStep, biggestStep);
    if (!poseIsOk()) {
      angle[j] = before;
      blocked = true;
    }
    sendJoint(j);
  }
  claw += constrain(clawGoal - claw, -2, 2);
  sendClaw();
}

void wakeUp() {
  if (state != ASLEEP) return;
  if (readChip(SERVO_BOARD, 0, 1) < 0) {
    message = "The servo board doesn't answer. Check its four wires.";
    return;
  }
  for (int j = 0; j < 5; j++) {
    angle[j] = MIDDLE[j];
    goal[j] = MIDDLE[j];
    sendJoint(j);
    delay(600);
  }
  claw = 0;
  clawGoal = 0;
  sendClaw();
  state = AWAKE;
  message = "Awake.";
}

void stopArm() {
  if (state != AWAKE && state != COPYING) return;
  for (int j = 0; j < 5; j++) goal[j] = angle[j];
  clawGoal = claw;
  parking = false;
  state = AWAKE;
  message = "Stopped. Holding still.";
}

void park() {
  if (state != AWAKE && state != COPYING) return;
  for (int j = 0; j < 5; j++) goal[j] = MIDDLE[j];
  parking = true;
  state = AWAKE;
  message = "Going back to the middle pose.";
}

void letGo() {
  bool parked = true;
  for (int j = 1; j < 4; j++) if (abs(angle[j] - MIDDLE[j]) > 5) parked = false;
  if (state != RESTARTED && !parked) {
    message = "Press Park first and wait until it gets there.";
    return;
  }
  for (int channel = 0; channel < 6; channel++) writeServoBoard(9 + 4 * channel, 0x10);
  state = ASLEEP;
  blocked = false;
  parking = false;
  message = "Asleep. Rest the arm on its boxes, then press Wake up.";
}

void startCopying() {
  if (state != AWAKE) return;
  stopArm();
  for (int j = 0; j < 6; j++) {
    lastReading[j] = readSensor(j);
    if (lastReading[j] < 0) {
      message = "Leader sensor " + String(j) + " doesn't answer.";
      return;
    }
    if (j < 5) wanted[j] = angle[j];
  }
  wanted[5] = 0;
  misses = 0;
  state = COPYING;
  message = "Copying the leader arm.";
}

void copyLeader() {
  for (int j = 0; j < 6; j++) {
    float reading = readSensor(j);
    if (reading < 0) {
      misses++;
      if (misses > 10) {
        stopArm();
        message = "Stopped: leader sensor " + String(j) + " doesn't answer.";
      }
      return;
    }
    float change = reading - lastReading[j];
    if (change > 180) change -= 360;
    if (change < -180) change += 360;
    lastReading[j] = reading;
    wanted[j] += change * LEADER_DIRECTION[j];
    if (j < 5) goal[j] = constrain(wanted[j], LOWEST[j], HIGHEST[j]);
    else clawGoal = constrain(wanted[5] * 100 / TRIGGER_TRAVEL, 0, 100);
  }
  misses = 0;
}

const char PAGE[] = R"HTML(<!doctype html>
<meta name="viewport" content="width=device-width">
<title>RoboArm</title>
<style>
  body { font: 18px sans-serif; max-width: 500px; margin: 20px auto; padding: 0 16px; }
  button { font-size: 18px; padding: 12px; margin: 4px 0; }
  #stop { background: #c00; color: white; width: 100%; padding: 20px; }
  label { display: block; margin-top: 14px; }
  input { width: 100%; height: 40px; }
</style>
<h1>RoboArm</h1>
<p id="message">Connecting</p>
<button id="stop" onclick="press('stop')">Stop</button>
<button onclick="press('wake')">Wake up</button>
<button onclick="press('copy')">Copy the leader arm</button>
<button onclick="press('park')">Park</button>
<button onclick="if (confirm('Is the arm resting on its boxes? It goes limp now.')) press('letgo')">Let go</button>
<div id="sliders"></div>
<script>
  const names = ['Base', 'Shoulder', 'Elbow', 'Wrist', 'Roll', 'Claw'];
  const low   = [-130, -15, -115, -90, -130, 0];
  const high  = [130, 160, 25, 90, 130, 100];
  let touching = false;

  let html = '';
  for (let i = 0; i < 6; i++) {
    html += `<label>${names[i]} <input type="range" id="slider${i}" min="${low[i]}" max="${high[i]}"
      onpointerdown="touching = true" onpointerup="touching = false"
      onchange="ask('/slider?joint=${i}&value=' + this.value)"></label>`;
  }
  document.getElementById('sliders').innerHTML = html;

  async function ask(address) {
    try {
      const answer = await fetch(address);
      const parts = (await answer.text()).split('|');
      document.getElementById('message').textContent = parts[0];
      if (touching) return;
      for (let i = 0; i < 6; i++) document.getElementById('slider' + i).value = parts[i + 1];
    } catch (error) {
      document.getElementById('message').textContent = 'No connection to the arm. The power switch still works.';
    }
  }
  function press(button) { ask('/button?name=' + button); }
  setInterval(() => ask('/status'), 500);
</script>
)HTML";

void showPage() {
  server.send(200, "text/html", PAGE);
}

void showStatus() {
  String answer = message;
  if (blocked) answer += " At a limit: table, base or reach. It won't go further that way.";
  for (int j = 0; j < 5; j++) answer += "|" + String(goal[j]);
  answer += "|" + String(clawGoal);
  server.send(200, "text/plain", answer);
}

void buttonPressed() {
  String name = server.arg("name");
  if (name == "stop") stopArm();
  if (name == "wake") wakeUp();
  if (name == "copy") startCopying();
  if (name == "park") park();
  if (name == "letgo") letGo();
  showStatus();
}

void sliderMoved() {
  int joint = server.arg("joint").toInt();
  float value = server.arg("value").toFloat();
  if (state == AWAKE) {
    message = "Awake.";
    parking = false;
    if (joint >= 0 && joint < 5) goal[joint] = constrain(value, LOWEST[joint], HIGHEST[joint]);
    if (joint == 5) clawGoal = constrain(value, 0, 100);
  }
  showStatus();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  for (int j = 0; j < 5; j++) angle[j] = goal[j] = MIDDLE[j];

  int mode = readChip(SERVO_BOARD, 0, 1);
  if (mode < 0) {
    message = "The servo board doesn't answer. Check its four wires.";
  } else if ((mode & 0x10) == 0) {
    state = RESTARTED;
    message = "The ESP32 restarted and the motors are still holding. Put the boxes under the arm, then press Let go.";
  } else {
    writeServoBoard(0xFE, 121);
    writeServoBoard(1, 0x04);
    writeServoBoard(0, 0x20);
    delay(5);
  }
  Serial.println(message);

  if (String(WIFI_PASSWORD) == "change me") {
    Serial.println("Pick your own Wi-Fi password at the top of the code first.");
    return;
  }
  WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
  server.on("/", showPage);
  server.on("/status", showStatus);
  server.on("/button", buttonPressed);
  server.on("/slider", sliderMoved);
  server.begin();
}

void loop() {
  server.handleClient();
  if (millis() - lastMove >= 20) {
    lastMove = millis();
    if (state == COPYING) copyLeader();
    if (state == AWAKE || state == COPYING) moveArm();
  }
}
