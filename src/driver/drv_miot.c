// Xiaomi module-side MIoT serial transport. Lines are ASCII, terminated by CR.
#include "drv_miot.h"
#include "../cmnds/cmd_public.h"
#include "../hal/hal_wifi.h"
#include "../logging/logging.h"
#include "../mqtt/new_mqtt.h"
#include "../new_cfg.h"
#include "../new_common.h"
#include "../new_pins.h"
#include "../quicktick.h"
#include "drv_ntp.h"
#include "drv_public.h"
#include "drv_uart.h"
#include <errno.h>
#include <limits.h>
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
#include "../httpserver/hass.h"
#endif

#if ENABLE_DRIVER_MIOT

#define MIOT_PROPERTIES 16
#define MIOT_QUEUE 16
#define MIOT_LINE 512
#define MIOT_TOKENS 128
#define MIOT_TIMEOUT 3000U

typedef struct {
	int siid, piid, channel, min, max, step;
	bool boolean, writable, known, read, reconcile;
	int value;
} miotProperty_t;

typedef struct {
	int property, value;
} miotWrite_t;

typedef enum { MIOT_IDLE,
			   MIOT_WRITE,
			   MIOT_READ } miotPending_t;

static miotProperty_t properties[MIOT_PROPERTIES];
static int propertyCount;
static miotWrite_t writes[MIOT_QUEUE];
static int queueHead, queueCount;
// HTTP commands and UART polling run in different tasks.
// Never hold this lock across UART output, channel callbacks,
// MQTT publication or script execution.
static SemaphoreHandle_t queueMutex;
static bool queueAccepting;
static int queueSpeedProperty = -1;
static miotPending_t pending;
static int pendingProperty;
static int readbackProperty = -1;
static int readCursor;
static bool preferWrite;
static unsigned int pendingSince, lastByte;
static int uartGeneration;
static int uartPort;
static unsigned int sessionGeneration;
static bool running, dropping;
static bool allowNetworkReset, networkResetRequested;
static const char *networkState;
static int applyingChannel = -1;
static int applyingValue;
static char line[MIOT_LINE + 1];
static size_t lineLength;
static unsigned int pollSeconds;
static bool MIoT_Int(const char *text, int *value);

#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
static int fanProperties[4];
typedef struct {
	int property, count;
	char labels[4][24];
} miotFanEnum_t;
static miotFanEnum_t fanMode, fanProfile;
static bool MIoT_FanConfigFits(const int *indices, miotFanEnum_t *mode);
static int fanTimerProperties[2];
static bool fanTimer;
static bool fanEnabled, fanDirty, fanMqttReady, fanPublishPending;
static char fanDiscoveryTopic[64] = "homeassistant";

static void MIoT_QueueFanDiscovery(const char *topic, const char *channel, const char *value) {
	if (MQTT_CancelQueuedPublish(topic, channel))
		MQTT_QueuePublish(topic, channel, value, OBK_PUBLISH_FLAG_RETAIN);
}

static void MIoT_ClearFan(void) {
	int i;
	const ENTITY_TYPE types[] = {HASS_FAN, HASS_SELECT, HASS_SELECT, HASS_PERCENT, CUSTOM_SENSOR};
	const char *titles[] = {NULL, "fan", "pr", "t", "r"};
	for (i = 0; i < 5; i++) {
		HassDeviceInfo *info;
		if ((i == 2 && !fanProfile.count) || (i >= 3 && !fanTimer))
			continue;
		info = hass_init_device_info(types[i], 0, NULL, NULL, 0, titles[i]);
		if (!info)
			continue;
		if (i == 1 || i == 2)
			snprintf(info->channel, sizeof(info->channel), "select/%s/config", info->unique_id);
		else if (i == 4)
			snprintf(info->channel, sizeof(info->channel), "sensor/%s/config", info->unique_id);
		MIoT_QueueFanDiscovery(fanDiscoveryTopic, info->channel, "");
		hass_free_device_info(info);
	}
	MIoT_QueueFanDiscovery(CFG_GetMQTTClientId(), "miot/fan/get", "");
}

static void MIoT_PublishFanState(void) {
	char state[256], extra[64];
	int i;
	if (!fanEnabled || !fanDirty || !MQTT_IsReady())
		return;
	for (i = 0; i < 4; i++)
		if (!properties[fanProperties[i]].known)
			return;
	snprintf(state, sizeof(state), "{\"power\":%s,\"speed\":%i,\"oscillation\":%s,\"angle\":%i}",
			 properties[fanProperties[0]].value ? "true" : "false", properties[fanProperties[1]].value,
			 properties[fanProperties[2]].value ? "true" : "false", properties[fanProperties[3]].value);
	if ((fanMode.count && !properties[fanMode.property].known) || (fanProfile.count && !properties[fanProfile.property].known))
		return;
	if (fanMode.count) {
		snprintf(extra, sizeof(extra), ",\"mode\":%i}", properties[fanMode.property].value);
		strcpy(state + strlen(state) - 1, extra);
	}
	if (fanProfile.count) {
		snprintf(extra, sizeof(extra), ",\"profile\":%i}", properties[fanProfile.property].value);
		strcpy(state + strlen(state) - 1, extra);
	}
	if (fanTimer) {
		if (!properties[fanTimerProperties[0]].known || !properties[fanTimerProperties[1]].known)
			return;
		snprintf(extra, sizeof(extra), ",\"timer\":%i,\"remaining\":%i}", properties[fanTimerProperties[0]].value, properties[fanTimerProperties[1]].value);
		strcpy(state + strlen(state) - 1, extra);
	}
	// Publish the current snapshot directly: reusable queue slots can reorder states.
	if (MQTT_Publish(CFG_GetMQTTClientId(), "miot/fan/get", state, OBK_PUBLISH_FLAG_RETAIN) == OBK_PUBLISH_OK)
		fanDirty = false;
}

static commandResult_t MIoT_FanCommand(char **tokens, int count) {
	int indices[4], i, j, channel;
	miotProperty_t *speed, *angle;
	int64_t options;
	if (count == 1 && !strcmp(tokens[0], "off")) {
		if (fanEnabled)
			MIoT_ClearFan();
		fanEnabled = false;
		xSemaphoreTake(queueMutex, (portTickType)-1);
		queueSpeedProperty = -1;
		xSemaphoreGive(queueMutex);
		return CMD_RES_OK;
	}
	if (count != 4)
		return CMD_RES_BAD_ARGUMENT;
	for (i = 0; i < 4; i++) {
		indices[i] = -1;
		if (!MIoT_Int(tokens[i], &channel))
			return CMD_RES_BAD_ARGUMENT;
		for (j = 0; j < propertyCount; j++)
			if (properties[j].channel == channel && properties[j].writable)
				indices[i] = j;
		if (indices[i] < 0)
			return CMD_RES_BAD_ARGUMENT;
		for (j = 0; j < i; j++)
			if (indices[i] == indices[j])
				return CMD_RES_BAD_ARGUMENT;
		if ((fanMode.count && indices[i] == fanMode.property) || (fanProfile.count && indices[i] == fanProfile.property))
			return CMD_RES_BAD_ARGUMENT;
		if (fanTimer && (indices[i] == fanTimerProperties[0] || indices[i] == fanTimerProperties[1]))
			return CMD_RES_BAD_ARGUMENT;
	}
	speed = &properties[indices[1]];
	angle = &properties[indices[3]];
	options = ((int64_t)angle->max - angle->min) / angle->step + 1;
	if (!properties[indices[0]].boolean || properties[indices[0]].step != 1 || !properties[indices[2]].boolean || properties[indices[2]].step != 1 || speed->boolean || speed->min < 1 || speed->max <= speed->min || speed->step != 1 || angle->boolean || options < 2 || options > 16)
		return CMD_RES_BAD_ARGUMENT;
	if (!MIoT_FanConfigFits(indices, &fanMode))
		return CMD_RES_BAD_ARGUMENT;
	if (!MQTT_CancelQueuedPublish(CFG_GetMQTTClientId(), "miot/fan/get"))
		return CMD_RES_ERROR;
	memcpy(fanProperties, indices, sizeof(indices));
	fanEnabled = fanDirty = true;
	xSemaphoreTake(queueMutex, (portTickType)-1);
	queueSpeedProperty = indices[1];
	xSemaphoreGive(queueMutex);
	CMD_ExecuteCommand("scheduleHADiscovery 1", 0);
	return CMD_RES_OK;
}

static commandResult_t MIoT_FanEnumCommand(char **tokens, int count) {
	miotFanEnum_t candidate = {0}, *target, *other;
	miotProperty_t *p;
	int i, j, channel;
	if (!fanEnabled || count < 3 || count > 6 || !MIoT_Int(tokens[1], &channel))
		return CMD_RES_BAD_ARGUMENT;
	if (!strcmp(tokens[0], "preset")) {
		target = &fanMode;
		other = &fanProfile;
	} else if (!strcmp(tokens[0], "profile")) {
		target = &fanProfile;
		other = &fanMode;
	} else
		return CMD_RES_BAD_ARGUMENT;
	candidate.property = -1;
	for (i = 0; i < propertyCount; i++)
		if (properties[i].channel == channel)
			candidate.property = i;
	if (candidate.property < 0)
		return CMD_RES_BAD_ARGUMENT;
	p = &properties[candidate.property];
	candidate.count = count - 2;
	if (!p->writable || p->boolean || p->step != 1 || (int64_t)p->max - p->min + 1 != candidate.count || (other->count && other->property == candidate.property))
		return CMD_RES_BAD_ARGUMENT;
	if (fanTimer && (candidate.property == fanTimerProperties[0] || candidate.property == fanTimerProperties[1]))
		return CMD_RES_BAD_ARGUMENT;
	for (i = 0; i < 4; i++)
		if (fanProperties[i] == candidate.property)
			return CMD_RES_BAD_ARGUMENT;
	for (i = 0; i < candidate.count; i++) {
		if (!*tokens[i + 2] || strlen(tokens[i + 2]) >= sizeof(candidate.labels[i]))
			return CMD_RES_BAD_ARGUMENT;
		if (tokens[i + 2][0] == '_' || tokens[i + 2][strlen(tokens[i + 2]) - 1] == '_')
			return CMD_RES_BAD_ARGUMENT;
		for (j = 0; tokens[i + 2][j]; j++) {
			char c = tokens[i + 2][j];
			if (!isalnum((unsigned char)c) && c != '_')
				return CMD_RES_BAD_ARGUMENT;
			candidate.labels[i][j] = c == '_' ? ' ' : c;
		}
		for (j = 0; j < i; j++)
			if (!strcmp(candidate.labels[i], candidate.labels[j]))
				return CMD_RES_BAD_ARGUMENT;
	}
	if (target == &fanMode && !MIoT_FanConfigFits(fanProperties, &candidate))
		return CMD_RES_BAD_ARGUMENT;
	*target = candidate;
	fanDirty = true;
	CMD_ExecuteCommand("scheduleHADiscovery 1", 0);
	return CMD_RES_OK;
}

static commandResult_t MIoT_FanTimerCommand(char **tokens, int count) {
	int indices[2], i, j, channel;
	if (!fanEnabled || count != 2)
		return CMD_RES_BAD_ARGUMENT;
	for (i = 0; i < 2; i++) {
		if (!MIoT_Int(tokens[i], &channel))
			return CMD_RES_BAD_ARGUMENT;
		indices[i] = -1;
		for (j = 0; j < propertyCount; j++)
			if (properties[j].channel == channel)
				indices[i] = j;
		if (indices[i] < 0 || properties[indices[i]].boolean || properties[indices[i]].min != 0 || properties[indices[i]].max < 1 || properties[indices[i]].step != 1 || properties[indices[i]].writable != (i == 0))
			return CMD_RES_BAD_ARGUMENT;
		for (j = 0; j < 4; j++)
			if (indices[i] == fanProperties[j])
				return CMD_RES_BAD_ARGUMENT;
		if ((fanMode.count && indices[i] == fanMode.property) || (fanProfile.count && indices[i] == fanProfile.property))
			return CMD_RES_BAD_ARGUMENT;
	}
	if (indices[0] == indices[1] || properties[indices[0]].max != properties[indices[1]].max)
		return CMD_RES_BAD_ARGUMENT;
	memcpy(fanTimerProperties, indices, sizeof(indices));
	fanTimer = fanDirty = true;
	CMD_ExecuteCommand("scheduleHADiscovery 1", 0);
	return CMD_RES_OK;
}

static void MIoT_FanEnumDiscovery(HassDeviceInfo *info, miotFanEnum_t *binding, bool preset) {
	miotProperty_t *p = &properties[binding->property];
	cJSON *options;
	char text[256], values[112] = "[";
	int i;
	options = cJSON_AddArrayToObject(info->root, preset ? "pr_modes" : "ops");
	for (i = 0; i < binding->count; i++) {
		cJSON_AddItemToArray(options, cJSON_CreateString(binding->labels[i]));
		snprintf(values + strlen(values), sizeof(values) - strlen(values), "%s'%s'", i ? "," : "", binding->labels[i]);
	}
	strcat(values, "]");
	snprintf(text, sizeof(text), "%i %i {{ %s.index(value) + (%i) }}", p->siid, p->piid, values, p->min);
	cJSON_AddStringToObject(info->root, preset ? "pr_mode_cmd_tpl" : "cmd_tpl", text);
	snprintf(text, sizeof(text), "{{ %s[value_json.%s - (%i)] }}", values, preset ? "mode" : "profile", p->min);
	cJSON_AddStringToObject(info->root, preset ? "pr_mode_val_tpl" : "val_tpl", text);
}

static void MIoT_SendFanDiscovery(const char *topic, HassDeviceInfo *info) {
	const char *json = hass_build_discovery_json(info);
	// A serialization failure must not delete a previously retained entity.
	if (json && *json)
		MIoT_QueueFanDiscovery(topic, info->channel, json);
}
#endif

static bool MIoT_IsCurrent(unsigned int generation) {
	return running && sessionGeneration == generation && uartPort == UART_GetSelectedPortIndex() && uartGeneration == get_g_uart_init_counter();
}

static bool MIoT_Int(const char *text, int *value) {
	char *end;
	long number;
	if (!text || !*text || (*text != '-' && !isdigit((unsigned char)*text)))
		return false;
	errno = 0;
	number = strtol(text, &end, 10);
	if (*end || errno == ERANGE || number < INT_MIN || number > INT_MAX)
		return false;
	*value = (int)number;
	return true;
}

// A bounded tokenizer is independent of the global command tokenizer, including
// when channel updates invoke scripts while a UART message is being processed.
static int MIoT_Tokenize(char *text, char **tokens, int capacity) {
	int count = 0;
	while (*text) {
		while (*text == ' ' || *text == '\t')
			text++;
		if (!*text)
			break;
		if (count == capacity)
			return -1;
		tokens[count++] = text;
		while (*text && *text != ' ' && *text != '\t')
			text++;
		if (*text)
			*text++ = 0;
	}
	return count;
}

static int MIoT_Find(int siid, int piid) {
	int i;
	for (i = 0; i < propertyCount; i++)
		if (properties[i].siid == siid && properties[i].piid == piid)
			return i;
	return -1;
}

static void MIoT_Send(const char *text) {
	unsigned int generation = sessionGeneration;
	while (*text && MIoT_IsCurrent(generation))
		UART_SendByte((byte)*text++);
	if (MIoT_IsCurrent(generation))
		UART_SendByte('\r');
}

static void MIoT_ReadAll(void) {
	int i;
	for (i = 0; i < propertyCount; i++)
		properties[i].read = true;
}

static const char *MIoT_NetworkState(void) {
	if (networkResetRequested)
		return "unprov";
	// The shared connected flag can also be set by an AP event.
	if (Main_IsOpenAccessPointMode())
		return "uap";
	if (Main_IsConnectedToWiFi()) {
#if ENABLE_MQTT
		// This is the MCU's notification-enabled state, also for a local broker.
		if (MQTT_IsReady())
			return "cloud";
#endif
		return "local";
	}
	if (*CFG_GetWiFiSSID()
#if ALLOW_SSID2
		|| *CFG_GetWiFiSSID2()
#endif
	)
		return "offline";
	return "unprov";
}

static void MIoT_ResetSession(void) {
	int i;
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	fanPublishPending = false;
#endif
	if (queueMutex) {
		xSemaphoreTake(queueMutex, (portTickType)-1);
		queueHead = queueCount = 0;
		xSemaphoreGive(queueMutex);
	}
	networkState = NULL;
	pending = MIOT_IDLE;
	readbackProperty = -1;
	readCursor = 0;
	preferWrite = false;
	for (i = 0; i < propertyCount; i++) {
		properties[i].known = false;
		properties[i].reconcile = false;
	}
	MIoT_ReadAll();
}

static bool MIoT_Value(int index, const char *text, int *value) {
	miotProperty_t *p = &properties[index];
	if (p->boolean) {
		if (!strcmp(text, "true"))
			*value = 1;
		else if (!strcmp(text, "false"))
			*value = 0;
		else
			return false;
	} else if (!MIoT_Int(text, value))
		return false;
	return *value >= p->min && *value <= p->max;
}

static void MIoT_Apply(int index, int value) {
	miotProperty_t *p = &properties[index];
	int previous = applyingChannel;
	int previousValue = applyingValue;
	unsigned int generation = sessionGeneration;
	p->known = true;
	p->value = value;
	p->reconcile = false;
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	fanDirty = fanPublishPending = true;
#endif
	applyingChannel = p->channel;
	applyingValue = value;
	CHANNEL_Set(p->channel, value, 0);
	if (sessionGeneration == generation) {
		applyingChannel = previous;
		applyingValue = previousValue;
	}
}

static bool MIoT_QueueWrite(int index, int value, unsigned int generation) {
	miotProperty_t *p;
	int slot;
	bool accepted = false;
	xSemaphoreTake(queueMutex, (portTickType)-1);
	if (!queueAccepting || generation != sessionGeneration || index < 0 || index >= propertyCount)
		goto done;
	p = &properties[index];
	if (!p->writable || value < p->min || value > p->max || ((int64_t)value - p->min) % p->step)
		goto done;
	// Replace only consecutive unsent fan speeds. Other writes preserve ordering,
	// especially power changes; the in-flight request and its readback stay intact.
	if (index == queueSpeedProperty && queueCount) {
		slot = (queueHead + queueCount - 1) % MIOT_QUEUE;
		if (writes[slot].property == index) {
			writes[slot].value = value;
			accepted = true;
			goto done;
		}
	}
	if (queueCount == MIOT_QUEUE)
		goto done;
	slot = (queueHead + queueCount) % MIOT_QUEUE;
	writes[slot].property = index;
	writes[slot].value = value;
	queueCount++;
	accepted = true;
done:
	xSemaphoreGive(queueMutex);
	return accepted;
}

static void MIoT_FinishRequest(void) {
	if (pending == MIOT_WRITE)
		readbackProperty = pendingProperty;
	pending = MIOT_IDLE;
}

static void MIoT_RequestRead(int index) {
	char reply[96];
	properties[index].read = false;
	pending = MIOT_READ;
	pendingProperty = index;
	pendingSince = g_timeMs;
	snprintf(reply, sizeof(reply), "down get_properties %i %i", properties[index].siid, properties[index].piid);
	MIoT_Send(reply);
}

// Finish silently ignored requests without replaying writes. Readback stays
// urgent; background reads rotate and share polls with queued writes.
static void MIoT_Poll(void) {
	char reply[96];
	const char *state;
	int i, offset, index, value;
	miotProperty_t *p;
	MIoT_FinishRequest();
	if (readbackProperty >= 0) {
		index = readbackProperty;
		readbackProperty = -1;
		MIoT_RequestRead(index);
		return;
	}
	state = MIoT_NetworkState();
	if (!networkState || strcmp(networkState, state)) {
		networkState = state;
		snprintf(reply, sizeof(reply), "down MIIO_net_change %s", state);
		MIoT_Send(reply);
		return;
	}
	xSemaphoreTake(queueMutex, (portTickType)-1);
	if (!queueCount || !preferWrite) {
		for (offset = 0; offset < propertyCount; offset++) {
			i = (readCursor + offset) % propertyCount;
			if (properties[i].read) {
				readCursor = (i + 1) % propertyCount;
				preferWrite = true;
				xSemaphoreGive(queueMutex);
				MIoT_RequestRead(i);
				return;
			}
		}
	}
	if (queueCount) {
		index = writes[queueHead].property;
		value = writes[queueHead].value;
		queueHead = (queueHead + 1) % MIOT_QUEUE;
		queueCount--;
		xSemaphoreGive(queueMutex);
		preferWrite = false;
		p = &properties[index];
		pending = MIOT_WRITE;
		pendingProperty = index;
		pendingSince = g_timeMs;
		if (p->boolean)
			snprintf(reply, sizeof(reply), "down set_properties %i %i %s", p->siid, p->piid, value ? "true" : "false");
		else
			snprintf(reply, sizeof(reply), "down set_properties %i %i %i", p->siid, p->piid, value);
		MIoT_Send(reply);
		return;
	}
	xSemaphoreGive(queueMutex);
	MIoT_Send("down none");
}

static bool MIoT_Properties(char **tokens, int count, bool result) {
	unsigned int generation = sessionGeneration;
	int i, siid, piid, code, index, value;
	int indices[MIOT_PROPERTIES], values[MIOT_PROPERTIES], found = 0;
	int stride = 3;
	if (result) {
		// We issue one property per request. Failed reads omit the value token.
		if (pending == MIOT_IDLE || count < 4 || !MIoT_Int(tokens[3], &code))
			return false;
		stride = pending == MIOT_READ && code == 0 ? 4 : 3;
		if (count != 1 + stride)
			return false;
	}
	if (count < 1 + stride || (count - 1) % stride)
		return false;
	// Validate the whole frame before publishing any of it.
	for (i = 1; i < count; i += stride) {
		if (!MIoT_Int(tokens[i], &siid) || !MIoT_Int(tokens[i + 1], &piid) || siid <= 0 || piid <= 0)
			return false;
		index = MIoT_Find(siid, piid);
		if (result) {
			if (index != pendingProperty || !MIoT_Int(tokens[i + 2], &code))
				return false;
			if (code) {
				addLogAdv(LOG_WARN, LOG_FEATURE_DRV, "MIoT property %i.%i error %i", siid, piid, code);
				continue;
			}
			if (pending == MIOT_WRITE)
				continue; // write success is not state evidence
		}
		if (index < 0)
			continue; // unconfigured notifications are acknowledged
		if (!MIoT_Value(index, tokens[i + stride - 1], &value) || found == MIOT_PROPERTIES)
			return false;
		indices[found] = index;
		values[found++] = value;
	}
	for (i = 0; i < found; i++) {
		MIoT_Apply(indices[i], values[i]);
		if (!MIoT_IsCurrent(generation))
			return false;
	}
	return true;
}

static void MIoT_Process(void) {
	unsigned int generation = sessionGeneration;
	char *tokens[MIOT_TOKENS];
	char reply[64];
	int count = MIoT_Tokenize(line, tokens, MIOT_TOKENS);
	if (count <= 0) {
		MIoT_Send("error");
		return;
	}
	if (!strcmp(tokens[0], "get_down") && count == 1)
		MIoT_Poll();
	else if (!strcmp(tokens[0], "model") && count == 2) {
		MIoT_ResetSession();
		addLogAdv(LOG_INFO, LOG_FEATURE_DRV, "MIoT model %s", tokens[1]);
		MIoT_Send("ok");
	} else if (!strcmp(tokens[0], "properties_changed")) {
		bool valid = MIoT_Properties(tokens, count, false);
		if (MIoT_IsCurrent(generation))
			MIoT_Send(valid ? "ok" : "error");
	} else if (!strcmp(tokens[0], "result")) {
		bool valid = MIoT_Properties(tokens, count, true);
		if (!MIoT_IsCurrent(generation))
			return;
		MIoT_FinishRequest();
		MIoT_Send(valid ? "ok" : "error");
	} else if (!strcmp(tokens[0], "net") && count == 1) {
		networkState = MIoT_NetworkState();
		MIoT_Send(networkState);
	} else if (!strcmp(tokens[0], "restore") && count == 1 && allowNetworkReset) {
		MIoT_Send("ok");
		if (!MIoT_IsCurrent(generation))
			return;
		if (!networkResetRequested) {
			xSemaphoreTake(queueMutex, (portTickType)-1);
			queueAccepting = false;
			networkResetRequested = true;
			xSemaphoreGive(queueMutex);
			MIoT_ResetSession();
			CFG_SetWiFiSSID("");
			CFG_SetWiFiPass("");
			CFG_SetWiFiSSID2("");
			CFG_SetWiFiPass2("");
			CFG_Save_SetupTimer();
			RESET_ScheduleModuleReset(3);
		}
	} else if (!strcmp(tokens[0], "mac") && count == 1) {
		char mac[32];
		MIoT_Send(HAL_GetMACStr(mac));
	} else if (!strcmp(tokens[0], "time")) {
		// A zero reply explicitly means the time source is not ready.
#if ENABLE_NTP
		if (NTP_IsTimeSynced() && count == 2 && !strcmp(tokens[1], "posix")) {
			snprintf(reply, sizeof(reply), "%u", NTP_GetCurrentTimeWithoutOffset());
			MIoT_Send(reply);
		} else
#endif
			MIoT_Send("0");
	} else if ((!strcmp(tokens[0], "mcu_version") && count == 2) || (!strcmp(tokens[0], "ble_config") && count >= 2) || (!strcmp(tokens[0], "set_mcu_auto_ota") && count == 2) || !strcmp(tokens[0], "event_occured") || !strcmp(tokens[0], "error")) {
		MIoT_Send("ok");
	} else {
		// Factory erase and OTA are not exposed by this transport. Network reset
		// requires an explicit opt-in and preserves all other configuration.
		MIoT_Send("error");
	}
}

void MIoT_RunFrame(void) {
	int c, i;
	unsigned int generation = sessionGeneration;
	if (!MIoT_IsCurrent(generation))
		return;
	// Reconcile after Channel_OnChanged has finished its GPIO and event work.
	for (i = 0; i < propertyCount; i++) {
		if (properties[i].reconcile)
			MIoT_Apply(i, properties[i].value);
		if (!MIoT_IsCurrent(generation))
			return;
	}
	if (lineLength && (unsigned int)(g_timeMs - lastByte) > MIOT_TIMEOUT) {
		lineLength = 0;
		dropping = true;
	}
	while (MIoT_IsCurrent(generation) && UART_GetDataSize()) {
		c = UART_GetByte(0);
		UART_ConsumeBytes(1);
		lastByte = g_timeMs;
		if (c == '\r') {
			line[lineLength] = 0;
			if (dropping)
				MIoT_Send("error");
			else
				MIoT_Process();
			if (!MIoT_IsCurrent(generation))
				return;
			lineLength = 0;
			dropping = false;
		} else if (c == '\n' && !lineLength && !dropping) {
			// tolerate CRLF without treating LF as another command
		} else if (c < 32 || c > 126 || lineLength == MIOT_LINE) {
			lineLength = 0;
			dropping = true;
		} else if (!dropping)
			line[lineLength++] = (char)c;
	}
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	// Coalesce confirmed updates after draining UART; the slow tick retries failures.
	if (fanPublishPending) {
		fanPublishPending = false;
		MIoT_PublishFanState();
	}
#endif
}

#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
static HassDeviceInfo *MIoT_BuildFanConfig(const int *indices, miotFanEnum_t *mode) {
	HassDeviceInfo *info;
	miotProperty_t *power, *speed, *oscillation;
	char command[CGF_MQTT_CLIENT_ID_SIZE + 24], text[256];
	power = &properties[indices[0]];
	speed = &properties[indices[1]];
	oscillation = &properties[indices[2]];
	snprintf(command, sizeof(command), "cmnd/%s/miotSet", CFG_GetMQTTClientId());
	info = hass_init_device_info(HASS_FAN, 0, "true", "false", 0, NULL);
	if (!info)
		return NULL;
	cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString("Fan"));
	cJSON_AddStringToObject(info->root, "cmd_t", command);
	snprintf(text, sizeof(text), "%i %i {{value}}", power->siid, power->piid);
	cJSON_AddStringToObject(info->root, "cmd_tpl", text);
	cJSON_AddStringToObject(info->root, "stat_t", "~/miot/fan/get");
	cJSON_AddStringToObject(info->root, "stat_val_tpl", "{{ 'true' if value_json.power else 'false' }}");
	cJSON_AddStringToObject(info->root, "pct_cmd_t", command);
	snprintf(text, sizeof(text), "{%% if value|int < %i %%}%i %i false{%% else %%}%i %i {{value}}{%% endif %%}", speed->min, power->siid, power->piid, speed->siid, speed->piid);
	cJSON_AddStringToObject(info->root, "pct_cmd_tpl", text);
	cJSON_AddStringToObject(info->root, "pct_stat_t", "~/miot/fan/get");
	snprintf(text, sizeof(text), "{{ value_json.speed if value_json.power else %i }}", speed->min - 1);
	cJSON_AddStringToObject(info->root, "pct_val_tpl", text);
	cJSON_AddNumberToObject(info->root, "spd_rng_min", speed->min);
	cJSON_AddNumberToObject(info->root, "spd_rng_max", speed->max);
	cJSON_AddStringToObject(info->root, "osc_cmd_t", command);
	snprintf(text, sizeof(text), "%i %i {{value}}", oscillation->siid, oscillation->piid);
	cJSON_AddStringToObject(info->root, "osc_cmd_tpl", text);
	cJSON_AddStringToObject(info->root, "osc_stat_t", "~/miot/fan/get");
	cJSON_AddStringToObject(info->root, "osc_val_tpl", "{{ 'true' if value_json.oscillation else 'false' }}");
	cJSON_AddStringToObject(info->root, "pl_osc_on", "true");
	cJSON_AddStringToObject(info->root, "pl_osc_off", "false");
	if (mode->count) {
		cJSON_AddStringToObject(info->root, "pr_mode_cmd_t", command);
		cJSON_AddStringToObject(info->root, "pr_mode_stat_t", "~/miot/fan/get");
		MIoT_FanEnumDiscovery(info, mode, true);
	}
	cJSON_AddBoolToObject(info->root, "ret", false);
	return info;
}

static bool MIoT_FanConfigFits(const int *indices, miotFanEnum_t *mode) {
	HassDeviceInfo *info = MIoT_BuildFanConfig(indices, mode);
	bool fits;
	if (!info)
		return false;
	fits = cJSON_PrintPreallocated(info->root, info->json, HASS_JSON_SIZE, 0);
	hass_free_device_info(info);
	return fits;
}
#endif

void MIoT_OnHassDiscovery(const char *topic) {
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	HassDeviceInfo *info;
	miotProperty_t *angle;
	char command[CGF_MQTT_CLIENT_ID_SIZE + 24], text[256];
	int i, optionCount;
	cJSON *options;
	if (!fanEnabled || !MIoT_IsCurrent(sessionGeneration) || strlen(topic) >= sizeof(fanDiscoveryTopic))
		return;
	strcpy(fanDiscoveryTopic, topic);
	angle = &properties[fanProperties[3]];
	snprintf(command, sizeof(command), "cmnd/%s/miotSet", CFG_GetMQTTClientId());
	info = MIoT_BuildFanConfig(fanProperties, &fanMode);
	if (!info)
		return;
	MIoT_SendFanDiscovery(topic, info);
	hass_free_device_info(info);
	info = hass_init_device_info(HASS_SELECT, 0, NULL, NULL, 0, "fan");
	if (!info)
		return;
	snprintf(info->channel, sizeof(info->channel), "select/%s/config", info->unique_id);
	cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString("Swing angle"));
	cJSON_AddStringToObject(info->root, "cmd_t", command);
	snprintf(text, sizeof(text), "%i %i {{value}}", angle->siid, angle->piid);
	cJSON_AddStringToObject(info->root, "cmd_tpl", text);
	cJSON_AddStringToObject(info->root, "stat_t", "~/miot/fan/get");
	cJSON_AddStringToObject(info->root, "val_tpl", "{{ value_json.angle }}");
	cJSON_AddBoolToObject(info->root, "ret", false);
	options = cJSON_AddArrayToObject(info->root, "ops");
	optionCount = (int)(((int64_t)angle->max - angle->min) / angle->step + 1);
	for (i = 0; i < optionCount; i++) {
		snprintf(text, sizeof(text), "%i", (int)((int64_t)angle->min + (int64_t)i * angle->step));
		cJSON_AddItemToArray(options, cJSON_CreateString(text));
	}
	MIoT_SendFanDiscovery(topic, info);
	hass_free_device_info(info);
	if (fanProfile.count) {
		info = hass_init_device_info(HASS_SELECT, 0, NULL, NULL, 0, "pr");
		if (!info)
			return;
		snprintf(info->channel, sizeof(info->channel), "select/%s/config", info->unique_id);
		cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString("Natural wind profile"));
		cJSON_AddStringToObject(info->root, "cmd_t", command);
		cJSON_AddStringToObject(info->root, "stat_t", "~/miot/fan/get");
		cJSON_AddBoolToObject(info->root, "ret", false);
		MIoT_FanEnumDiscovery(info, &fanProfile, false);
		MIoT_SendFanDiscovery(topic, info);
		hass_free_device_info(info);
	}
	if (fanTimer) {
		for (i = 0; i < 2; i++) {
			info = hass_init_device_info(i ? CUSTOM_SENSOR : HASS_PERCENT, 0, NULL, NULL, 0, i ? "r" : "t");
			if (!info)
				return;
			if (i)
				snprintf(info->channel, sizeof(info->channel), "sensor/%s/config", info->unique_id);
			cJSON_ReplaceItemInObject(info->root, "name", cJSON_CreateString(i ? "Auto off remaining" : "Auto off timer"));
			cJSON_AddStringToObject(info->root, "stat_t", "~/miot/fan/get");
			cJSON_AddStringToObject(info->root, "val_tpl", i ? "{{ value_json.remaining }}" : "{{ value_json.timer }}");
			cJSON_AddStringToObject(info->root, "unit_of_meas", "min");
			cJSON_AddStringToObject(info->root, "ic", "mdi:timer-outline");
			if (!i) {
				miotProperty_t *duration = &properties[fanTimerProperties[0]];
				cJSON_AddStringToObject(info->root, "cmd_t", command);
				snprintf(text, sizeof(text), "%i %i {{value|int}}", duration->siid, duration->piid);
				cJSON_AddStringToObject(info->root, "cmd_tpl", text);
				cJSON_AddNumberToObject(info->root, "min", 0);
				cJSON_AddNumberToObject(info->root, "max", duration->max);
				cJSON_AddNumberToObject(info->root, "step", 1);
				cJSON_AddStringToObject(info->root, "mode", "box");
				cJSON_AddBoolToObject(info->root, "ret", false);
			} else
				cJSON_AddStringToObject(info->root, "dev_cla", "duration");
			MIoT_SendFanDiscovery(topic, info);
			hass_free_device_info(info);
		}
	}
	fanDirty = true;
#else
	(void)topic;
#endif
}

void MIoT_RunEverySecond(void) {
	if (!MIoT_IsCurrent(sessionGeneration))
		return;
	if (pending != MIOT_IDLE && (unsigned int)(g_timeMs - pendingSince) >= MIOT_TIMEOUT) {
		if (pending == MIOT_READ)
			properties[pendingProperty].read = true;
		MIoT_FinishRequest();
	}
	if (++pollSeconds >= 10) {
		pollSeconds = 0;
		MIoT_ReadAll();
	}
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	if (MQTT_IsReady() && !fanMqttReady && fanEnabled)
		CMD_ExecuteCommand("scheduleHADiscovery 1", 0);
	fanMqttReady = MQTT_IsReady();
	MIoT_PublishFanState();
#endif
}

void MIoT_OnChannelChanged(int channel, int value) {
	int i;
	unsigned int generation = sessionGeneration;
	if (!MIoT_IsCurrent(generation))
		return;
	// Consume only the direct echo. Scripts run later in CHANNEL_Set and may
	// deliberately request a different value on this same channel.
	if (channel == applyingChannel && value == applyingValue) {
		applyingChannel = -1;
		return;
	}
	for (i = 0; i < propertyCount; i++) {
		if (properties[i].channel != channel)
			continue;
		if (!MIoT_QueueWrite(i, value, generation)) {
			if (!MIoT_IsCurrent(generation))
				return;
			if (properties[i].known)
				properties[i].reconcile = true;
			else
				properties[i].read = true;
			addLogAdv(LOG_WARN, LOG_FEATURE_DRV, "MIoT rejected channel %i value %i", channel, value);
		}
		return;
	}
}

static commandResult_t MIoT_Command(const void *context, const char *cmd, const char *args, int flags) {
	char buffer[192], *tokens[9];
	int count, siid, piid, index, value;
	unsigned int generation = sessionGeneration;
	(void)context;
	(void)flags;
	if (!MIoT_IsCurrent(generation) || strlen(args) >= sizeof(buffer))
		return CMD_RES_BAD_ARGUMENT;
	strcpy(buffer, args);
	count = MIoT_Tokenize(buffer, tokens, 9);
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	if (!stricmp(cmd, "miotFan") || !stricmp(cmd, "miotFanEnum") || !stricmp(cmd, "miotFanTimer")) {
		commandResult_t result;
		// Reject reentrant calls rather than racing discovery, state publication or stop.
		if (!DRV_Mutex_Take(0))
			return CMD_RES_ERROR;
		if (!MIoT_IsCurrent(generation))
			result = CMD_RES_ERROR;
		else if (!stricmp(cmd, "miotFan"))
			result = MIoT_FanCommand(tokens, count);
		else if (!stricmp(cmd, "miotFanEnum"))
			result = MIoT_FanEnumCommand(tokens, count);
		else
			result = MIoT_FanTimerCommand(tokens, count);
		DRV_Mutex_Free();
		return result;
	}
#endif
	if (!stricmp(cmd, "miotAllowNetworkReset")) {
		if (count != 1 || !MIoT_Int(tokens[0], &value) || (value != 0 && value != 1))
			return CMD_RES_BAD_ARGUMENT;
		allowNetworkReset = value != 0;
		return CMD_RES_OK;
	}
	if (!stricmp(cmd, "miotPoll")) {
		if (count)
			return CMD_RES_BAD_ARGUMENT;
		MIoT_ReadAll();
		return CMD_RES_OK;
	}
	if (count < 2 || !MIoT_Int(tokens[0], &siid) || !MIoT_Int(tokens[1], &piid) || siid <= 0 || piid <= 0)
		return CMD_RES_BAD_ARGUMENT;
	index = MIoT_Find(siid, piid);
	if (!stricmp(cmd, "miotMap")) {
		miotProperty_t p = {0};
		int i, writable;
		p.step = 1;
		if ((count != 7 && count != 8) || index >= 0 || propertyCount == MIOT_PROPERTIES || !MIoT_Int(tokens[2], &p.channel) || p.channel < 0 || p.channel >= CHANNEL_MAX || !MIoT_Int(tokens[4], &p.min) || !MIoT_Int(tokens[5], &p.max) || p.min > p.max || !MIoT_Int(tokens[6], &writable) || (writable != 0 && writable != 1) || (count == 8 && (!MIoT_Int(tokens[7], &p.step) || p.step <= 0)))
			return CMD_RES_BAD_ARGUMENT;
		if (!strcmp(tokens[3], "bool")) {
			p.boolean = true;
			if (p.min != 0 || p.max != 1)
				return CMD_RES_BAD_ARGUMENT;
		} else if (strcmp(tokens[3], "int"))
			return CMD_RES_BAD_ARGUMENT;
		for (i = 0; i < propertyCount; i++)
			if (properties[i].channel == p.channel)
				return CMD_RES_BAD_ARGUMENT;
		p.siid = siid;
		p.piid = piid;
		p.writable = writable;
		p.read = true;
		properties[propertyCount++] = p;
		return CMD_RES_OK;
	}
	if (index < 0)
		return CMD_RES_BAD_ARGUMENT;
	if (!stricmp(cmd, "miotRead") && count == 2) {
		properties[index].read = true;
		return CMD_RES_OK;
	}
	if (!stricmp(cmd, "miotSet") && count == 3 && MIoT_Value(index, tokens[2], &value)) {
		if (((int64_t)value - properties[index].min) % properties[index].step)
			return CMD_RES_BAD_ARGUMENT;
		return MIoT_QueueWrite(index, value, generation) ? CMD_RES_OK : CMD_RES_ERROR;
	}
	return CMD_RES_BAD_ARGUMENT;
}

// startDriver MIoT [TXPin RXPin]
void MIoT_Init(void) {
	int txPin = -1, rxPin = -1;
	// A start without a command leaves another command's arguments in the tokenizer.
	if (Tokenizer_GetArgsCount() == 3 && !wal_stricmp(Tokenizer_GetArg(0), "MIoT")) {
		txPin = Tokenizer_GetArgInteger(1);
		rxPin = Tokenizer_GetArgInteger(2);
	}
	// Keep the mutex across restarts: an older producer may still be waiting.
	if (!queueMutex)
		queueMutex = xSemaphoreCreateMutex();
	if (!queueMutex) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "MIoT queue mutex allocation failed");
		return;
	}
	xSemaphoreTake(queueMutex, (portTickType)-1);
	queueAccepting = false;
	queueSpeedProperty = -1;
	sessionGeneration++;
	xSemaphoreGive(queueMutex);
	propertyCount = 0;
	lineLength = 0;
	dropping = false;
	allowNetworkReset = networkResetRequested = false;
	applyingChannel = -1;
	pollSeconds = 0;
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	fanEnabled = fanDirty = fanMqttReady = false;
	fanMode.count = fanProfile.count = 0;
	fanTimer = false;
	strcpy(fanDiscoveryTopic, "homeassistant");
#endif
	MIoT_ResetSession();
	UART_InitReceiveRingBuffer(2048);
	uartPort = UART_GetSelectedPortIndex();
	uartGeneration = UART_InitUARTPins(115200, 0, false, txPin, rxPin);
	xSemaphoreTake(queueMutex, (portTickType)-1);
	running = queueAccepting = true;
	xSemaphoreGive(queueMutex);
	// clang-format off
	//cmddetail:{"name":"miotMap","args":"SIID PIID Channel bool|int Min Max Writable [Step]",
	//cmddetail:"descr":"Map a MIoT property to an OpenBeken channel. Writable is 0 or 1; Step defaults to 1. Mappings are polled and refreshed after writes. See docs/MIoT.md.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotMap 2 5 2 int 1 100 1"}
	CMD_RegisterCommand("miotMap", MIoT_Command, NULL);
	//cmddetail:{"name":"miotSet","args":"SIID PIID Value",
	//cmddetail:"descr":"Queue a validated mapped-property write. Boolean values must be true or false. Writes are followed by readback.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotSet 2 1 true"}
	CMD_RegisterCommand("miotSet", MIoT_Command, NULL);
	//cmddetail:{"name":"miotRead","args":"SIID PIID",
	//cmddetail:"descr":"Schedule a mapped-property read on the next MCU poll.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotRead 2 5"}
	CMD_RegisterCommand("miotRead", MIoT_Command, NULL);
	//cmddetail:{"name":"miotPoll","args":"",
	//cmddetail:"descr":"Schedule fresh reads of all MIoT mappings.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotPoll"}
	CMD_RegisterCommand("miotPoll", MIoT_Command, NULL);
	//cmddetail:{"name":"miotAllowNetworkReset","args":"0|1",
	//cmddetail:"descr":"Allow MCU restore requests to clear both Wi-Fi networks and reboot into setup. Disabled on driver start; other configuration is preserved.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotAllowNetworkReset 1"}
	CMD_RegisterCommand("miotAllowNetworkReset", MIoT_Command, NULL);
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	//cmddetail:{"name":"miotFan","args":"PowerChannel SpeedChannel OscillationChannel AngleChannel|off",
	//cmddetail:"descr":"Bind existing writable MIoT mappings to an MQTT fan and swing-angle select. Speed requires integer steps; angle permits 2 to 16 options. off removes discovery.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotFan 1 2 3 4"}
	CMD_RegisterCommand("miotFan", MIoT_Command, NULL);
	//cmddetail:{"name":"miotFanEnum","args":"preset|profile Channel Label...",
	//cmddetail:"descr":"Add up to four named integer options to the fan's preset mode or profile select. Use underscores for spaces; labels follow the mapped range in order. See docs/MIoT.md.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotFanEnum preset 5 Direct Natural Sleep"}
	CMD_RegisterCommand("miotFanEnum", MIoT_Command, NULL);
	//cmddetail:{"name":"miotFanTimer","args":"DurationChannel RemainingChannel",
	//cmddetail:"descr":"Add a minute-based auto-off number and remaining-time sensor to the fan. Duration must be writable, remaining read-only, with matching integer ranges from zero and unit steps. Zero cancels. See docs/MIoT.md.",
	//cmddetail:"fn":"MIoT_Command","file":"driver/drv_miot.c","requires":"MIoT","examples":"miotFanTimer 7 8"}
	CMD_RegisterCommand("miotFanTimer", MIoT_Command, NULL);
#endif
	// clang-format on
}

void MIoT_Stop(void) {
	if (queueMutex)
		xSemaphoreTake(queueMutex, (portTickType)-1);
	queueAccepting = running = false;
	queueSpeedProperty = -1;
	sessionGeneration++;
	if (queueMutex)
		xSemaphoreGive(queueMutex);
#if ENABLE_HA_DISCOVERY && ENABLE_MQTT
	if (fanEnabled)
		MIoT_ClearFan();
	fanEnabled = false;
#endif
	MIoT_ResetSession();
	propertyCount = 0;
	lineLength = 0;
}

#endif
