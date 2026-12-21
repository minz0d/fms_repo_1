#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/string.h>

#ifdef AMODE_SIGNAL_WIFI
#include "wifi_link.h"
#endif

#ifndef AMODE_SIGNAL_HEAD
#define AMODE_SIGNAL_HEAD 1
#endif

namespace {
#if AMODE_SIGNAL_HEAD == 1
constexpr char kNamespace[] = "/esp32_signal_demo";
constexpr char kHead[] = "A";
#elif AMODE_SIGNAL_HEAD == 2
constexpr char kNamespace[] = "/esp32_signal_demo/b";
constexpr char kHead[] = "B";
#elif AMODE_SIGNAL_HEAD == 3
constexpr char kNamespace[] = "/esp32_signal_demo/c";
constexpr char kHead[] = "C";
#else
#error AMODE_SIGNAL_HEAD must be 1, 2 or 3
#endif

constexpr uint8_t kPins[] = {27, 26, 25};
constexpr const char *kColors[] = {"RED", "YELLOW", "GREEN"};
constexpr size_t kDomain = 71;
constexpr int kOff = -1;
constexpr unsigned long kPingIntervalMs = 1000;
constexpr unsigned long kStateIntervalMs = 500;

char commandBuffer[32];
char stateBuffer[100];
std_msgs__msg__String commandMessage{};
std_msgs__msg__String stateMessage{};
rclc_support_t support{};
rcl_node_t node;
rcl_subscription_t cmd;
rcl_publisher_t state;
rclc_executor_t executor;
rcl_allocator_t allocator;

bool armed = false;
bool activeHigh = true;
int color = kOff;
const char *lastCommand = "STARTUP";
const char *result = "OK";

bool connected = false;
bool supportReady = false;
unsigned int missedPings = 0;
unsigned long lastPing = 0;
unsigned long lastState = 0;

void clearErrorOnFailure(rcl_ret_t status) {
  if (status != RCL_RET_OK) {
    rcl_reset_error();
  }
}

void showColor(int nextColor) {
  if (armed) {
    for (uint8_t pin : kPins) {
      digitalWrite(pin, activeHigh ? LOW : HIGH);
    }
    if (nextColor != kOff) {
      digitalWrite(kPins[nextColor], activeHigh ? HIGH : LOW);
    }
  }
  color = nextColor;
}

void disarm() {
  showColor(kOff);
  for (uint8_t pin : kPins) {
    pinMode(pin, INPUT);
  }
  armed = false;
}

void publishState() {
  const char *name = color == kOff ? "OFF" : kColors[color];
  stateMessage.data.size = snprintf(
      stateBuffer, sizeof(stateBuffer), "color=%s mode=%s command=%s result=%s head=%s",
      name, armed ? (activeHigh ? "ARMED_HIGH" : "ARMED_LOW") : "DISARMED",
      lastCommand, result, kHead);
  clearErrorOnFailure(rcl_publish(&state, &stateMessage, nullptr));
  lastState = millis();
}

void handleCommand(const void *input) {
  const auto &data = static_cast<const std_msgs__msg__String *>(input)->data;
  const auto matches = [&data](const char *command) {
    const size_t length = strlen(command);
    return data.size == length && memcmp(data.data, command, length) == 0;
  };

  lastCommand = "UNKNOWN";
  result = "UNKNOWN_COMMAND";
  for (size_t index = 0; index < sizeof(kPins) / sizeof(kPins[0]); ++index) {
    if (matches(kColors[index])) {
      lastCommand = kColors[index];
      result = armed ? "OK" : "DISARMED";
      if (armed) {
        showColor(static_cast<int>(index));
      }
      publishState();
      return;
    }
  }

  if (matches("OFF")) {
    lastCommand = "OFF";
    result = "OK";
    showColor(kOff);
  } else if (matches("DISARM")) {
    lastCommand = "DISARM";
    result = "OK";
    disarm();
  } else if (matches("STATUS")) {
    lastCommand = "STATUS";
    result = "OK";
  } else if (matches("ARM HIGH") || matches("ARM LOW")) {
    const bool high = matches("ARM HIGH");
    lastCommand = high ? "ARM_HIGH" : "ARM_LOW";
    if (armed && activeHigh != high) {
      result = "DISARM_FIRST";
    } else {
      activeHigh = high;
      for (uint8_t pin : kPins) {
        digitalWrite(pin, activeHigh ? LOW : HIGH);
        pinMode(pin, OUTPUT);
      }
      armed = true;
      showColor(kOff);
      result = "OK";
    }
  }
  publishState();
}

bool createEntities() {
  auto options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&options, allocator) != RCL_RET_OK) {
    return false;
  }
  supportReady = rcl_init_options_set_domain_id(&options, kDomain) == RCL_RET_OK &&
                 rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator) == RCL_RET_OK;
  clearErrorOnFailure(rcl_init_options_fini(&options));
  const auto *messageType = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String);
  return supportReady &&
         rclc_node_init_default(&node, "lamp_controller", kNamespace, &support) == RCL_RET_OK &&
         rclc_subscription_init_default(&cmd, &node, messageType, "cmd") == RCL_RET_OK &&
         rclc_publisher_init_best_effort(&state, &node, messageType, "state") == RCL_RET_OK &&
         rclc_executor_init(&executor, &support.context, 1, &allocator) == RCL_RET_OK &&
         rclc_executor_add_subscription(&executor, &cmd, &commandMessage, handleCommand, ON_NEW_DATA) == RCL_RET_OK;
}

void destroyEntities() {
  if (supportReady) {
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
    if (executor.handles != nullptr) {
      clearErrorOnFailure(rclc_executor_fini(&executor));
    }
    if (rcl_publisher_is_valid(&state)) {
      clearErrorOnFailure(rcl_publisher_fini(&state, &node));
    }
    if (rcl_subscription_is_valid(&cmd)) {
      clearErrorOnFailure(rcl_subscription_fini(&cmd, &node));
    }
    if (rcl_node_is_valid(&node)) {
      clearErrorOnFailure(rcl_node_fini(&node));
    }
    clearErrorOnFailure(rclc_support_fini(&support));
  }
  support = {};
  supportReady = false;
  node = rcl_get_zero_initialized_node();
  cmd = rcl_get_zero_initialized_subscription();
  state = rcl_get_zero_initialized_publisher();
  executor = rclc_executor_get_zero_initialized_executor();
}
}  // namespace

void setup() {
  disarm();
  allocator = rcl_get_default_allocator();
  commandMessage.data.data = commandBuffer;
  commandMessage.data.capacity = sizeof(commandBuffer);
  stateMessage.data.data = stateBuffer;
  stateMessage.data.capacity = sizeof(stateBuffer);
  node = rcl_get_zero_initialized_node();
  cmd = rcl_get_zero_initialized_subscription();
  state = rcl_get_zero_initialized_publisher();
  executor = rclc_executor_get_zero_initialized_executor();
#ifdef AMODE_SIGNAL_WIFI
  setupWifiTransport();
#else
  set_microros_transports();
#endif
}

void loop() {
#ifdef AMODE_SIGNAL_WIFI
  pollWifiProvisioning();
#endif
  if (millis() - lastPing >= kPingIntervalMs) {
    lastPing = millis();
    const bool agentAvailable =
#ifdef AMODE_SIGNAL_WIFI
        wifiTransportReady() &&
#endif
        rmw_uros_ping_agent(80, 1) == RMW_RET_OK;
    if (!connected && agentAvailable) {
      connected = createEntities();
      if (connected) {
        publishState();
      } else {
        rcl_reset_error();
        destroyEntities();
      }
    } else if (connected) {
      missedPings = agentAvailable ? 0 : missedPings + 1;
      if (missedPings >= 2) {
        disarm();
        lastCommand = "AGENT_LOST";
        result = "OK";
        destroyEntities();
        connected = false;
        missedPings = 0;
      }
    }
  }
  if (connected) {
    clearErrorOnFailure(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)));
    if (millis() - lastState >= kStateIntervalMs) {
      publishState();
    }
  }
  delay(2);
}
