/*
 * Copyright (c) 2025 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include <unity.h>
#include <zephyr/fff.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/task_wdt/task_wdt.h>
#include <zephyr/logging/log.h>
#include <modem/nrf_modem_lib.h>
#include <modem/lte_lc.h>
#include <modem/ntn.h>

#include "app_common.h"
#include "network.h"

LOG_MODULE_REGISTER(network_module_test, LOG_LEVEL_DBG);

DEFINE_FFF_GLOBALS;

FAKE_VALUE_FUNC(int, nrf_modem_lib_init);
FAKE_VALUE_FUNC(int, task_wdt_feed, int);
FAKE_VALUE_FUNC(int, task_wdt_add, uint32_t, task_wdt_callback_t, void *);
FAKE_VOID_FUNC(lte_lc_register_handler, lte_lc_evt_handler_t);
FAKE_VALUE_FUNC(int, lte_lc_offline);
FAKE_VALUE_FUNC(int, lte_lc_connect_async, lte_lc_evt_handler_t);
FAKE_VALUE_FUNC(int, lte_lc_pdn_default_ctx_events_enable);
FAKE_VALUE_FUNC(int, lte_lc_normal);
FAKE_VALUE_FUNC(int, lte_lc_func_mode_set, enum lte_lc_func_mode);
FAKE_VALUE_FUNC(int, lte_lc_system_mode_set, enum lte_lc_system_mode,
		enum lte_lc_system_mode_preference);
FAKE_VALUE_FUNC(int, lte_lc_system_mode_get, enum lte_lc_system_mode *,
		enum lte_lc_system_mode_preference *);
FAKE_VALUE_FUNC(int, lte_lc_cellular_profile_configure,
		struct lte_lc_cellular_profile *);
FAKE_VALUE_FUNC(int, lte_lc_conn_eval_params_get, struct lte_lc_conn_eval_params *);
FAKE_VOID_FUNC(ntn_register_handler, ntn_evt_handler_t);
FAKE_VALUE_FUNC(int, ntn_location_set, double, double, float, uint32_t);

ZBUS_MSG_SUBSCRIBER_DEFINE(test_subscriber);
ZBUS_CHAN_ADD_OBS(network_chan, test_subscriber, 0);

static lte_lc_evt_handler_t module_lte_handler;
static enum lte_lc_system_mode test_modem_sys_mode = LTE_LC_SYSTEM_MODE_LTEM_NBIOT_GPS;

static int lte_lc_system_mode_set_custom_fake(enum lte_lc_system_mode mode,
					      enum lte_lc_system_mode_preference preference)
{
	ARG_UNUSED(preference);

	test_modem_sys_mode = mode;

	return 0;
}

static int lte_lc_system_mode_get_custom_fake(enum lte_lc_system_mode *mode,
					      enum lte_lc_system_mode_preference *preference)
{
	if (mode != NULL) {
		*mode = test_modem_sys_mode;
	}

	if (preference != NULL) {
		*preference = LTE_LC_SYSTEM_MODE_PREFER_AUTO;
	}

	return 0;
}

static void lte_lc_register_handler_custom_fake(lte_lc_evt_handler_t handler)
{
	module_lte_handler = handler;
}

static int lte_lc_pdn_default_ctx_events_enable_custom_fake(void)
{
	struct lte_lc_evt evt = {
		.type = LTE_LC_EVT_PDN,
		.pdn = { .type = LTE_LC_EVT_PDN_DEACTIVATED, .cid = 0 },
	};

	if (module_lte_handler != NULL) {
		module_lte_handler(&evt);
	}

	return 0;
}

static int lte_lc_connect_async_custom_fake(lte_lc_evt_handler_t handler)
{
	struct lte_lc_evt evt = {
		.type = LTE_LC_EVT_PDN,
		.pdn = { .type = LTE_LC_EVT_PDN_ACTIVATED, .cid = 0 },
	};

	module_lte_handler = handler;

	if (module_lte_handler != NULL) {
		module_lte_handler(&evt);
	}

	return 0;
}

static int lte_lc_offline_custom_fake(void)
{
	struct lte_lc_evt evt = {
		.type = LTE_LC_EVT_PDN,
		.pdn = { .type = LTE_LC_EVT_PDN_DEACTIVATED, .cid = 0 },
	};

	if (module_lte_handler != NULL) {
		module_lte_handler(&evt);
	}

	return 0;
}

static int lte_lc_connect_async_search_only_fake(lte_lc_evt_handler_t handler)
{
	module_lte_handler = handler;

	return 0;
}

static void purge_network_messages(void)
{
	const struct zbus_channel *chan;
	struct network_msg msg;

	while (zbus_sub_wait_msg(&test_subscriber, &chan, &msg, K_NO_WAIT) == 0) {
		;
	}
}

static void wait_for_msg(struct network_msg *msg, enum network_msg_type expected)
{
	const struct zbus_channel *chan;
	int err;
	uint64_t end_time = k_uptime_get() + 3000;

	while (k_uptime_get() < end_time) {
		err = zbus_sub_wait_msg(&test_subscriber, &chan, msg, K_MSEC(200));
		if (err == -ENOMSG) {
			continue;
		}

		TEST_ASSERT_EQUAL(0, err);
		TEST_ASSERT_EQUAL_PTR(&network_chan, chan);

		if (msg->type == expected) {
			return;
		}

		LOG_DBG("Ignoring network message type %d", msg->type);
	}

	TEST_FAIL_MESSAGE("Timeout waiting for network message");
}

void setUp(void)
{
	RESET_FAKE(task_wdt_feed);
	RESET_FAKE(task_wdt_add);
	RESET_FAKE(lte_lc_offline);
	RESET_FAKE(lte_lc_connect_async);
	RESET_FAKE(lte_lc_pdn_default_ctx_events_enable);
	RESET_FAKE(lte_lc_normal);
	RESET_FAKE(lte_lc_func_mode_set);
	RESET_FAKE(lte_lc_system_mode_set);
	RESET_FAKE(lte_lc_system_mode_get);
	RESET_FAKE(lte_lc_cellular_profile_configure);
	RESET_FAKE(lte_lc_conn_eval_params_get);
	RESET_FAKE(lte_lc_register_handler);
	RESET_FAKE(nrf_modem_lib_init);
	RESET_FAKE(ntn_register_handler);
	RESET_FAKE(ntn_location_set);

	test_modem_sys_mode = LTE_LC_SYSTEM_MODE_LTEM_NBIOT_GPS;
	lte_lc_system_mode_set_fake.custom_fake = lte_lc_system_mode_set_custom_fake;
	lte_lc_system_mode_get_fake.custom_fake = lte_lc_system_mode_get_custom_fake;
	lte_lc_register_handler_fake.custom_fake = lte_lc_register_handler_custom_fake;
	lte_lc_connect_async_fake.custom_fake = lte_lc_connect_async_custom_fake;
	lte_lc_offline_fake.custom_fake = lte_lc_offline_custom_fake;
	lte_lc_pdn_default_ctx_events_enable_fake.custom_fake =
		lte_lc_pdn_default_ctx_events_enable_custom_fake;
	lte_lc_cellular_profile_configure_fake.return_val = 0;
	ntn_location_set_fake.return_val = 0;

	k_sleep(K_MSEC(100));

	if (lte_lc_register_handler_fake.call_count > 0) {
		module_lte_handler = lte_lc_register_handler_fake.arg0_history[0];
	}
}

void tearDown(void)
{
	purge_network_messages();
}

void test_network_ntn_boot_disconnected(void)
{
	struct network_msg msg;

	wait_for_msg(&msg, NETWORK_DISCONNECTED);
}

void test_network_ntn_connect_tn(void)
{
	struct network_msg msg = { .type = NETWORK_CONNECT_TN };
	int err;

	err = zbus_chan_pub(&network_chan, &msg, K_SECONDS(1));
	TEST_ASSERT_EQUAL(0, err);

	k_sleep(K_MSEC(50));
	wait_for_msg(&msg, NETWORK_CONNECTED_TN);
}

void test_network_ntn_tn_search_failed(void)
{
	struct network_msg msg = { .type = NETWORK_DISCONNECT };
	struct lte_lc_evt pdn_down = {
		.type = LTE_LC_EVT_PDN,
		.pdn = { .type = LTE_LC_EVT_PDN_DEACTIVATED, .cid = 0 },
	};
	struct lte_lc_evt search_done = {
		.type = LTE_LC_EVT_MODEM_EVENT,
		.modem_evt.type = LTE_LC_MODEM_EVT_SEARCH_DONE,
	};
	int err;

	/* Return to idle after prior connect test */
	err = zbus_chan_pub(&network_chan, &msg, K_SECONDS(1));
	TEST_ASSERT_EQUAL(0, err);

	k_sleep(K_MSEC(50));
	TEST_ASSERT_NOT_NULL(module_lte_handler);
	module_lte_handler(&pdn_down);
	wait_for_msg(&msg, NETWORK_DISCONNECTED);

	lte_lc_connect_async_fake.custom_fake = lte_lc_connect_async_search_only_fake;

	msg.type = NETWORK_CONNECT_TN;
	err = zbus_chan_pub(&network_chan, &msg, K_SECONDS(1));
	TEST_ASSERT_EQUAL(0, err);

	k_sleep(K_MSEC(100));
	TEST_ASSERT_NOT_NULL(module_lte_handler);

	module_lte_handler(&search_done);

	wait_for_msg(&msg, NETWORK_TN_SEARCH_FAILED);

	lte_lc_connect_async_fake.custom_fake = lte_lc_connect_async_custom_fake;
}

void test_network_ntn_psm_params_update(void)
{
	struct network_msg msg;
	struct lte_lc_evt evt = {
		.type = LTE_LC_EVT_PSM_UPDATE,
		.psm_cfg = { .tau = 3600, .active_time = 16 },
	};

	if (module_lte_handler != NULL) {
		module_lte_handler(&evt);
	}

	wait_for_msg(&msg, NETWORK_PSM_PARAMS);
	TEST_ASSERT_EQUAL(3600, msg.psm_cfg.tau);
	TEST_ASSERT_EQUAL(16, msg.psm_cfg.active_time);
}

extern int unity_main(void);

int main(void)
{
	(void)unity_main();

	return 0;
}
