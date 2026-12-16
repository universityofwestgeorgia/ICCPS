#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <espnow.h>

const uint32_t MAGIC = 0xC0110555;
const uint8_t WIFI_CHANNEL = 1;
const uint32_t SEND_INTERVAL_MS = 50;
const uint32_t DEBOUNCE_MS = 20;
const uint32_t LINK_TIMEOUT_MS = 500;
const uint32_t HOME_HOLD_MS = 500;
const uint8_t ACK_MARKER = 0xA5;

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

uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t CAR_MAC[6] = {0xCC, 0xDB, 0xA7, 0x97, 0x9B, 0x74};
const uint8_t BUTTON_PINS[4] = {D1, D2, D5, D6};

struct ButtonState
{
  bool rawPressed;
  bool stablePressed;
  uint32_t changedAt;
};
ButtonState buttons[4] = {};

uint32_t lastSendAt = 0;
Command lastReported = STOP;
volatile uint32_t radioFailures = 0;
uint32_t reportedFailures = 0;
bool radioReady = false;
uint8_t lastRawMask = 0xFF;
uint32_t homeButtonsSince = 0;
volatile uint32_t lastCarAckAt = 0;
bool linkWasActive = false;

const char *commandName(Command command)
{
  switch (command)
  {
  case FORWARD:
    return "FORWARD";
  case BACKWARD:
    return "BACKWARD";
  case LEFT:
    return "LEFT";
  case RIGHT:
    return "RIGHT";
  case FORWARD_LEFT:
    return "FORWARD_LEFT";
  case FORWARD_RIGHT:
    return "FORWARD_RIGHT";
  case BACKWARD_LEFT:
    return "BACKWARD_LEFT";
  case BACKWARD_RIGHT:
    return "BACKWARD_RIGHT";
  case HOME:
    return "HOME";
  default:
    return "STOP";
  }
}

Command commandForButtons(uint8_t mask)
{
  switch (mask)
  {
  // D1=RIGHT, D2=LEFT, D5=BACKWARD, D6=FORWARD.
  case 0x01:
    return RIGHT;
  case 0x02:
    return LEFT;
  case 0x04:
    return BACKWARD;
  case 0x08:
    return FORWARD;
  case 0x0A:
    return FORWARD_LEFT;
  case 0x09:
    return FORWARD_RIGHT;
  case 0x06:
    return BACKWARD_LEFT;
  case 0x05:
    return BACKWARD_RIGHT;
  default:
    return STOP;
  }
}

void onSend(uint8_t *mac, uint8_t status)
{
  (void)mac;
  if (status != 0)
    ++radioFailures;
}

void onReceive(uint8_t *mac, uint8_t *data, uint8_t length)
{
  if (!mac || !data || length != sizeof(Packet) || memcmp(mac, CAR_MAC, 6) != 0)
    return;
  Packet ack;
  memcpy(&ack, data, sizeof(ack));
  if (ack.magic == MAGIC && ack.command == ACK_MARKER)
    lastCarAckAt = millis();
}

void setButtonLed(bool on)
{
  digitalWrite(LED_BUILTIN, on ? LOW : HIGH);
}

void setLinkLed(bool on)
{
  digitalWrite(LED_BUILTIN_AUX, on ? LOW : HIGH);
}

void blinkStartup()
{
  for (int i = 0; i < 2; ++i)
  {
    setButtonLed(true);
    setLinkLed(true);
    delay(100);
    setButtonLed(false);
    setLinkLed(false);
    delay(100);
  }
}

void setup()
{
  Serial.begin(115200);
  for (uint8_t i = 0; i < 4; ++i)
  {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
  }
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LED_BUILTIN_AUX, OUTPUT);
  setButtonLed(false);
  setLinkLed(false);
  blinkStartup();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(WIFI_CHANNEL);
  Serial.printf("GAR remote | STA MAC %s | channel %u\n", WiFi.macAddress().c_str(), WIFI_CHANNEL);

  if (esp_now_init() != 0)
  {
    Serial.println("ERROR: esp_now_init failed");
    return;
  }
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  esp_now_register_send_cb(onSend);
  esp_now_register_recv_cb(onReceive);
  if (esp_now_add_peer(BROADCAST_MAC, ESP_NOW_ROLE_SLAVE,
                       WIFI_CHANNEL, nullptr, 0) != 0)
  {
    Serial.println("ERROR: cannot add broadcast peer");
    return;
  }
  if (esp_now_add_peer(CAR_MAC, ESP_NOW_ROLE_COMBO,
                       WIFI_CHANNEL, nullptr, 0) != 0)
  {
    Serial.println("ERROR: cannot add car peer");
    return;
  }
  radioReady = true;
  Serial.println("ESP-NOW ready");
}

void loop()
{
  const uint32_t now = millis();
  bool anyRawPressed = false;
  uint8_t rawMask = 0;
  uint8_t stableMask = 0;

  for (uint8_t i = 0; i < 4; ++i)
  {
    const bool pressed = digitalRead(BUTTON_PINS[i]) == LOW;
    anyRawPressed |= pressed;
    if (pressed)
      rawMask |= (1U << i);
    if (pressed != buttons[i].rawPressed)
    {
      buttons[i].rawPressed = pressed;
      buttons[i].changedAt = now;
    }
    if (now - buttons[i].changedAt >= DEBOUNCE_MS)
    {
      buttons[i].stablePressed = buttons[i].rawPressed;
    }
    if (buttons[i].stablePressed)
    {
      stableMask |= (1U << i);
    }
  }

  if (rawMask != lastRawMask)
  {
    lastRawMask = rawMask;
    Serial.printf("Buttons D1=%u D2=%u D5=%u D6=%u (1=pressed)\n",
                  (rawMask >> 0) & 1U, (rawMask >> 1) & 1U,
                  (rawMask >> 2) & 1U, (rawMask >> 3) & 1U);
  }

  // The LED follows physical button contact, independent of radio status.
  setButtonLed(anyRawPressed);
  const uint32_t lastAckAt = lastCarAckAt;
  const bool linkActive = lastAckAt != 0 && now - lastAckAt <= LINK_TIMEOUT_MS;
  setLinkLed(linkActive);
  if (linkActive != linkWasActive)
  {
    Serial.println(linkActive ? "Car link: CONNECTED" : "Car link: LOST");
    linkWasActive = linkActive;
  }
  Command command = commandForButtons(stableMask);
  if (stableMask == 0x0F)
  {
    if (homeButtonsSince == 0)
      homeButtonsSince = now;
    command = now - homeButtonsSince >= HOME_HOLD_MS ? HOME : STOP;
  }
  else
  {
    homeButtonsSince = 0;
  }

  if (command != lastReported)
  {
    Serial.printf("Command: %s%s\n", commandName(command),
                  stableMask == 0x0F && command == STOP ? " (hold all four for HOME)" : stableMask != 0 && command == STOP ? " (invalid combination)"
                                                                                                                           : "");
    lastReported = command;
  }

  if (radioReady && now - lastSendAt >= SEND_INTERVAL_MS)
  {
    lastSendAt = now;
    Packet packet = {MAGIC, static_cast<uint8_t>(command)};
    const int result = esp_now_send(BROADCAST_MAC,
                                    reinterpret_cast<uint8_t *>(&packet),
                                    sizeof(packet));
    if (result != 0)
      Serial.printf("ESP-NOW send error: %d\n", result);
  }

  if (radioFailures != reportedFailures)
  {
    reportedFailures = radioFailures;
    Serial.printf("ESP-NOW send callback failures: %lu\n",
                  static_cast<unsigned long>(reportedFailures));
  }
  delay(1);
}
