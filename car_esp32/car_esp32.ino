#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint32_t MAGIC = 0xC0110555;
const uint8_t WIFI_CHANNEL = 1;
const uint32_t COMMAND_TIMEOUT_MS = 350;
const uint32_t ACK_INTERVAL_MS = 100;
const uint8_t ACK_MARKER = 0xA5;
const uint16_t MAX_ROUTE_STEPS = 256;
const uint32_t MAX_ROUTE_MS = 120000;
const uint32_t HOME_RELEASE_MS = 100;
const uint8_t LEFT_TURN_LEFT_DUTY = 115;
const uint8_t RIGHT_TURN_RIGHT_DUTY = 0;
const uint8_t BACKWARD_LEFT_RIGHT_DUTY = 0;
const uint8_t BACKWARD_RIGHT_LEFT_DUTY = 115;
const uint32_t MOTOR_PWM_HZ = 2000;
const uint8_t MOTOR_PWM_BITS = 8;
// HC-SR04 temporarily disabled. Wiring reserved: TRIG GPIO33, ECHO GPIO32.
// const uint32_t RANGE_INTERVAL_MS = 60;
// const float STOP_DISTANCE = 50.0;

enum Command : uint8_t
{
  STOP = 0,
  FORWARD = 1,
  BACKWARD = 2,
  LEFT = 3,
  RIGHT = 4,
  FORWARD_LEFT = 5,
  FORWARD_RIGHT = 6,
  BACKWARD_LEFT = 7,
  BACKWARD_RIGHT = 8,
  HOME = 9
};

struct __attribute__((packed)) Packet
{
  uint32_t magic;
  uint8_t command;
};
static_assert(sizeof(Packet) == 5, "ESP-NOW packet layout must be 5 bytes");

// ESP8266 STA MAC confirmed with esptool during phase 1.
const uint8_t REMOTE_MAC[6] = {0x84, 0xF3, 0xEB, 0x1E, 0x2B, 0xD4};

const int IN1_T = 16, IN2_T = 17, IN3_T = 18, IN4_T = 19;
const int IN1_R = 25, IN2_R = 26, IN3_R = 27, IN4_R = 14;
const int MOTOR_PINS[] = {IN1_T, IN2_T, IN3_T, IN4_T,
                          IN1_R, IN2_R, IN3_R, IN4_R};
bool motorPwmReady = false;
// const int TRIG_PIN = 33, ECHO_PIN = 32;

#if 0 // Re-enable this block when the HC-SR04 is repaired.
enum RangeStatus : uint8_t { RANGE_OK, RANGE_ECHO_HIGH, RANGE_TIMEOUT, RANGE_OUT_OF_RANGE };
RangeStatus lastRangeStatus = RANGE_TIMEOUT;
unsigned long lastEchoUs = 0;
float lastDistanceCm = NAN;
uint32_t rangeSamples = 0;
uint32_t rangeValid = 0;

const char *rangeStatusName(RangeStatus status) {
  switch (status) {
    case RANGE_OK: return "OK";
    case RANGE_ECHO_HIGH: return "ECHO_STUCK_HIGH";
    case RANGE_TIMEOUT: return "NO_ECHO_TIMEOUT";
    default: return "OUT_OF_RANGE";
  }
}
#endif

portMUX_TYPE packetMux = portMUX_INITIALIZER_UNLOCKED;
Command receivedCommand = STOP;
uint32_t lastReceivedAt = 0;
uint32_t receivedCount = 0;
uint32_t rejectedCount = 0;

struct RouteStep
{
  Command command;
  uint32_t durationMs;
};
RouteStep route[MAX_ROUTE_STEPS] = {};
uint16_t routeCount = 0;
uint32_t routeDurationMs = 0;
bool routeValid = true;
Command recordedCommand = STOP;
uint32_t recordedAt = 0;
Command motorCommand = STOP;
bool returningHome = false;
int16_t returnIndex = -1;
uint32_t returnStepAt = 0;
uint32_t homeReleaseAt = 0;
bool homeReleaseArmed = false;
bool homeButtonHeld = false;
bool waitForRelease = false;

void stopMotors()
{
  for (int pin : MOTOR_PINS)
  {
    if (motorPwmReady)
      ledcWrite(pin, 0);
    else
      digitalWrite(pin, LOW);
  }
}

void applyMotion(Command command)
{
  // ENA/ENB jumpers stay in place. PWM is applied only to the active IN pins.
  stopMotors();
  if (!motorPwmReady || command == STOP)
    return;
  const bool leftForward = command == FORWARD || command == RIGHT ||
                           command == FORWARD_LEFT || command == FORWARD_RIGHT;
  const bool rightForward = command == FORWARD || command == LEFT ||
                            command == FORWARD_LEFT || command == FORWARD_RIGHT;
  uint8_t leftDuty = 255;
  if (command == FORWARD_LEFT)
    leftDuty = LEFT_TURN_LEFT_DUTY;
  if (command == BACKWARD_RIGHT)
    leftDuty = BACKWARD_RIGHT_LEFT_DUTY;
  uint8_t rightDuty = 255;
  if (command == FORWARD_RIGHT)
    rightDuty = RIGHT_TURN_RIGHT_DUTY;
  if (command == BACKWARD_LEFT)
    rightDuty = BACKWARD_LEFT_RIGHT_DUTY;
  ledcWrite(leftForward ? IN1_T : IN2_T, leftDuty);
  ledcWrite(leftForward ? IN3_T : IN4_T, leftDuty);
  ledcWrite(rightForward ? IN2_R : IN1_R, rightDuty);
  ledcWrite(rightForward ? IN4_R : IN3_R, rightDuty);
}

void drive(Command command)
{
  if (command == motorCommand)
    return;
  applyMotion(command);
  motorCommand = command;
  Serial.printf("Applied command: %u\n", static_cast<unsigned>(command));
}

Command inverseCommand(Command command)
{
  switch (command)
  {
  case FORWARD:
    return BACKWARD;
  case BACKWARD:
    return FORWARD;
  case LEFT:
    return RIGHT;
  case RIGHT:
    return LEFT;
  case FORWARD_LEFT:
    return BACKWARD_RIGHT;
  case FORWARD_RIGHT:
    return BACKWARD_LEFT;
  case BACKWARD_LEFT:
    return FORWARD_RIGHT;
  case BACKWARD_RIGHT:
    return FORWARD_LEFT;
  default:
    return STOP;
  }
}

void invalidateRoute(const char *reason)
{
  if (routeValid)
    Serial.printf("HOME unavailable: %s\n", reason);
  routeValid = false;
  routeCount = 0;
  routeDurationMs = 0;
  recordedCommand = STOP;
}

void finishRecordedStep(uint32_t now)
{
  if (recordedCommand == STOP)
    return;
  const uint32_t duration = now - recordedAt;
  if (routeValid && duration != 0)
  {
    if (routeCount >= MAX_ROUTE_STEPS || duration > MAX_ROUTE_MS - routeDurationMs)
    {
      invalidateRoute("recording limit reached; restart the car to set a new origin");
    }
    else
    {
      route[routeCount++] = {recordedCommand, duration};
      routeDurationMs += duration;
    }
  }
  recordedCommand = STOP;
}

void applyManual(Command command, uint32_t now)
{
  if (command == recordedCommand)
  {
    if (command != STOP && routeValid &&
        now - recordedAt > MAX_ROUTE_MS - routeDurationMs)
    {
      invalidateRoute("recording limit reached; restart the car to set a new origin");
    }
    return;
  }
  finishRecordedStep(now);
  recordedCommand = command;
  recordedAt = now;
  drive(command);
}

void stopReturn(const char *reason)
{
  drive(STOP);
  returningHome = false;
  waitForRelease = true;
  invalidateRoute(reason);
}

void startReturn(uint32_t now)
{
  finishRecordedStep(now);
  drive(STOP);
  if (!routeValid || routeCount == 0)
  {
    Serial.println("HOME rejected: no complete recorded route");
    waitForRelease = true;
    return;
  }
  returningHome = true;
  returnIndex = routeCount - 1;
  returnStepAt = now;
  homeReleaseAt = 0;
  homeReleaseArmed = false;
  Serial.printf("HOME started: %u steps, %lu ms\n", routeCount,
                static_cast<unsigned long>(routeDurationMs));
  drive(inverseCommand(route[returnIndex].command));
}

void updateReturn(uint32_t now)
{
  while (returningHome && now - returnStepAt >= route[returnIndex].durationMs)
  {
    returnStepAt += route[returnIndex].durationMs;
    --returnIndex;
    if (returnIndex < 0)
    {
      drive(STOP);
      returningHome = false;
      waitForRelease = true;
      routeCount = 0;
      routeDurationMs = 0;
      Serial.println("HOME finished (timed estimate only)");
      return;
    }
    drive(inverseCommand(route[returnIndex].command));
  }
}

void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int length)
{
  if (!info || !info->src_addr || length != sizeof(Packet) || !data ||
      memcmp(info->src_addr, REMOTE_MAC, 6) != 0)
  {
    portENTER_CRITICAL(&packetMux);
    ++rejectedCount;
    portEXIT_CRITICAL(&packetMux);
    return;
  }
  Packet packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic != MAGIC || packet.command > HOME)
  {
    portENTER_CRITICAL(&packetMux);
    ++rejectedCount;
    portEXIT_CRITICAL(&packetMux);
    return;
  }
  portENTER_CRITICAL(&packetMux);
  receivedCommand = static_cast<Command>(packet.command);
  lastReceivedAt = millis();
  ++receivedCount;
  portEXIT_CRITICAL(&packetMux);
}

#if 0 // HC-SR04 disabled.
float measureDistanceCm() {
  ++rangeSamples;
  lastEchoUs = 0;
  lastDistanceCm = NAN;
  if (digitalRead(ECHO_PIN) == HIGH) {
    lastRangeStatus = RANGE_ECHO_HIGH;
    return NAN;
  }
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  const unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  lastEchoUs = duration;
  if (duration == 0) {
    lastRangeStatus = RANGE_TIMEOUT;
    return NAN;
  }
  const float cm = duration * 0.0343f / 2.0f;
  if (cm < 2.0f || cm > 400.0f) {
    lastRangeStatus = RANGE_OUT_OF_RANGE;
    return NAN;
  }
  lastRangeStatus = RANGE_OK;
  lastDistanceCm = cm;
  ++rangeValid;
  return cm;
}
#endif

void setup()
{
  Serial.begin(115200);
  for (int pin : MOTOR_PINS)
  {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  stopMotors();
  for (int pin : MOTOR_PINS)
  {
    if (!ledcAttach(pin, MOTOR_PWM_HZ, MOTOR_PWM_BITS))
    {
      for (int attachedPin : MOTOR_PINS)
        ledcDetach(attachedPin);
      stopMotors();
      Serial.println("ERROR: motor PWM initialization failed; motors remain stopped");
      return;
    }
  }
  motorPwmReady = true;
  stopMotors();
  // HC-SR04 disabled: GPIO33 and GPIO32 are not configured or read.

  if (!WiFi.STA.begin(false))
  {
    Serial.println("ERROR: Wi-Fi STA initialization failed; motors remain stopped");
    return;
  }
  uint8_t staMac[6] = {};
  if (esp_wifi_get_mac(WIFI_IF_STA, staMac) != ESP_OK ||
      esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK ||
      esp_now_register_recv_cb(onReceive) != ESP_OK)
  {
    Serial.println("ERROR: ESP-NOW initialization failed; motors remain stopped");
    return;
  }
  uint8_t actualChannel = 0;
  wifi_second_chan_t secondChannel = WIFI_SECOND_CHAN_NONE;
  if (esp_wifi_get_channel(&actualChannel, &secondChannel) != ESP_OK ||
      actualChannel != WIFI_CHANNEL)
  {
    Serial.println("ERROR: ESP-NOW channel mismatch; motors remain stopped");
    esp_now_deinit();
    return;
  }
  esp_now_peer_info_t remotePeer = {};
  memcpy(remotePeer.peer_addr, REMOTE_MAC, 6);
  remotePeer.channel = WIFI_CHANNEL;
  remotePeer.ifidx = WIFI_IF_STA;
  remotePeer.encrypt = false;
  if (esp_now_add_peer(&remotePeer) != ESP_OK)
  {
    Serial.println("ERROR: cannot add remote peer; motors remain stopped");
    esp_now_deinit();
    return;
  }
  Serial.printf("GAR car | STA MAC %02X:%02X:%02X:%02X:%02X:%02X | channel %u | MANUAL ready\n",
                staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5], actualChannel);
  Serial.println("HC-SR04 disabled; FORWARD has no front obstacle protection");
  Serial.println("Motor control ready: FORWARD/BACKWARD L=255 R=255; no straight trim");
  Serial.println("HOME recorder ready: 256 steps / 120 seconds max");
}

void loop()
{
  static bool linkWasActive = false;
  static uint32_t lastLinkReportAt = 0;
  static uint32_t lastReportedReject = 0;
  static uint32_t lastAckSentAt = 0;

  Command requested;
  uint32_t receivedAt, rxCount, rejects;
  portENTER_CRITICAL(&packetMux);
  requested = receivedCommand;
  receivedAt = lastReceivedAt;
  rxCount = receivedCount;
  rejects = rejectedCount;
  portEXIT_CRITICAL(&packetMux);

  const uint32_t now = millis();
  const bool linkActive = receivedAt != 0 &&
                          now - receivedAt <= COMMAND_TIMEOUT_MS;
  if (!linkActive || !motorPwmReady)
    requested = STOP;
  const bool homeEdge = requested == HOME && !homeButtonHeld;
  homeButtonHeld = requested == HOME;

  if (linkActive && (!linkWasActive || now - lastLinkReportAt >= 1000))
  {
    Serial.printf("ESP-NOW link active, valid packets: %lu\n",
                  static_cast<unsigned long>(rxCount));
    lastLinkReportAt = now;
  }
  else if (!linkActive && linkWasActive)
  {
    Serial.println("ESP-NOW timeout - STOP");
  }
  linkWasActive = linkActive;

  if (linkActive && now - lastAckSentAt >= ACK_INTERVAL_MS)
  {
    lastAckSentAt = now;
    Packet ack = {MAGIC, ACK_MARKER};
    if (esp_now_send(REMOTE_MAC, reinterpret_cast<uint8_t *>(&ack),
                     sizeof(ack)) != ESP_OK)
    {
      Serial.println("ESP-NOW car ACK send error");
    }
  }

  if (!linkActive || !motorPwmReady)
  {
    if (returningHome)
      stopReturn("radio timeout during return; restart to set a new origin");
    else
      applyManual(STOP, now);
    waitForRelease = true;
  }
  else if (returningHome)
  {
    // Releasing four buttons may briefly create two-button commands. Arm
    // cancellation only after STOP has been received continuously.
    if (!homeReleaseArmed)
    {
      if (requested == STOP)
      {
        if (homeReleaseAt == 0)
          homeReleaseAt = now;
        if (now - homeReleaseAt >= HOME_RELEASE_MS)
        {
          homeReleaseArmed = true;
          Serial.println("HOME: release confirmed; press any button to cancel");
        }
      }
      else
      {
        homeReleaseAt = 0;
      }
    }
    else if (requested != STOP)
    {
      stopReturn("operator cancelled; restart to set a new origin");
    }
    if (returningHome)
      updateReturn(now);
  }
  else if (waitForRelease)
  {
    applyManual(STOP, now);
    if (requested == STOP)
      waitForRelease = false;
  }
  else if (homeEdge)
  {
    startReturn(now);
  }
  else
  {
    applyManual(requested == HOME ? STOP : requested, now);
  }
  if (rejects != lastReportedReject)
  {
    lastReportedReject = rejects;
    Serial.printf("Rejected packets: %lu\n", static_cast<unsigned long>(rejects));
  }
  delay(1);
}
