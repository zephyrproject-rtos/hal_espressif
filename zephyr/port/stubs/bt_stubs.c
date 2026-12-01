#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_bt.h"

int btdm_osi_funcs_register(void *osi_funcs)
{
	(void)osi_funcs;
	return ESP_OK;
}

int btdm_controller_init(uint32_t config_mask, esp_bt_controller_config_t *config_opts)
{
	(void)config_mask;
	(void)config_opts;
	return ESP_OK;
}

void btdm_controller_deinit(void)
{
}

int btdm_controller_enable(esp_bt_mode_t mode)
{
	(void)mode;
	return ESP_OK;
}

void btdm_controller_disable(void)
{
}

uint8_t btdm_controller_get_mode(void)
{
	return 0;
}

const char *btdm_controller_get_compile_version(void)
{
	return "dummy_version";
}

void btdm_rf_bb_init_phase2(void)
{
}

#ifdef CONFIG_SOC_SERIES_ESP32
int btdm_dispatch_work_to_controller(workitem_handler_t callback, void *arg, bool blocking)
{
	(void)callback;
	(void)arg;
	(void)blocking;
	return ESP_OK;
}
#endif

void btdm_controller_enable_sleep(bool enable)
{
	(void)enable;
}

void btdm_controller_set_sleep_mode(uint8_t mode)
{
	(void)mode;
}

uint8_t btdm_controller_get_sleep_mode(void)
{
	return 0;
}

bool btdm_power_state_active(void)
{
	return true;
}

void btdm_wakeup_request(void)
{
}

void btdm_in_wakeup_requesting_set(bool in_wakeup_requesting)
{
	(void)in_wakeup_requesting;
}

#if defined(CONFIG_SOC_SERIES_ESP32C3) || defined(CONFIG_SOC_SERIES_ESP32S3)
typedef uint32_t btdm_vnd_ol_sig_t;
typedef void (*btdm_vnd_ol_task_func_t)(void *param);

int btdm_vnd_offload_task_register(btdm_vnd_ol_sig_t sig, btdm_vnd_ol_task_func_t func)
{
	(void)sig;
	(void)func;
	return ESP_OK;
}

int btdm_vnd_offload_task_deregister(btdm_vnd_ol_sig_t sig)
{
	(void)sig;
	return ESP_OK;
}

int r_btdm_vnd_offload_post(btdm_vnd_ol_sig_t sig, void *param)
{
	(void)sig;
	(void)param;
	return ESP_OK;
}
#endif

uint8_t btdm_sleep_clock_sync(void)
{
	return 0;
}

void sdk_config_extend_set_pll_track(bool enable)
{
	(void)enable;
}

bool btdm_lpclk_select_src(uint32_t sel)
{
	(void)sel;
	return true;
}

bool btdm_lpclk_set_div(uint32_t div)
{
	(void)div;
	return true;
}

int btdm_hci_tl_io_event_post(int event)
{
	(void)event;
	return ESP_OK;
}

bool API_vhci_host_check_send_available(void)
{
	return true;
}

void API_vhci_host_send_packet(uint8_t *data, uint16_t len)
{
	(void)data;
	(void)len;
}

int API_vhci_host_register_callback(const esp_vhci_host_callback_t *callback)
{
	(void)callback;
	return ESP_OK;
}

int ble_txpwr_set(int power_type, int power_level)
{
	(void)power_type;
	(void)power_level;
	return ESP_OK;
}

int ble_txpwr_get(int power_type)
{
	(void)power_type;
	return ESP_OK;
}

void ble_min_conn_interval_enable(uint16_t min_interval)
{
	(void)min_interval;
}

int bredr_txpwr_set(int min_power_level, int max_power_level)
{
	(void)min_power_level;
	(void)max_power_level;
	return ESP_OK;
}

int bredr_txpwr_get(int *min_power_level, int *max_power_level)
{
	(void)min_power_level;
	(void)max_power_level;
	return ESP_OK;
}

void bredr_sco_datapath_set(uint8_t data_path)
{
	(void)data_path;
}

void btdm_controller_scan_duplicate_list_clear(void)
{
}

void coex_pti_v2(void)
{
}

void esp_bt_controller_shutdown(void)
{
}

void sdk_config_set_bt_pll_track_enable(bool enable)
{
	(void)enable;
}

void sdk_config_set_uart_flow_ctrl_enable(bool enable)
{
	(void)enable;
}

void config_bt_funcs_reset(void)
{
}

void config_ble_funcs_reset(void)
{
}

void config_btdm_funcs_reset(void)
{
}

void bt_stack_enableSecCtrlVsCmd(bool en)
{
	(void)en;
}

void bt_stack_enableCoexVsCmd(bool en)
{
	(void)en;
}

void scan_stack_enableAdvFlowCtrlVsCmd(bool en)
{
	(void)en;
}

void adv_stack_enableClearLegacyAdvVsCmd(bool en)
{
	(void)en;
}

void advFilter_stack_enableDupExcListVsCmd(bool en)
{
	(void)en;
}

void chanSel_stack_enableSetCsaVsCmd(bool en)
{
	(void)en;
}

void ble_dtm_funcs_reset(void)
{
}

void ble_scan_funcs_reset(void)
{
}

void ble_42_adv_funcs_reset(void)
{
}

void ble_init_funcs_reset(void)
{
}

void ble_con_funcs_reset(void)
{
}

void ble_cca_funcs_reset(void)
{
}

void ble_ext_adv_funcs_reset(void)
{
}

void ble_ext_scan_funcs_reset(void)
{
}

void ble_base_funcs_reset(void)
{
}

void ble_enc_funcs_reset(void)
{
}

#if defined(CONFIG_SOC_SERIES_ESP32C2) || defined(CONFIG_SOC_SERIES_ESP32C5) || \
	defined(CONFIG_SOC_SERIES_ESP32C6) || defined(CONFIG_SOC_SERIES_ESP32C61) || \
	defined(CONFIG_SOC_SERIES_ESP32H2)

/* Forward declarations of opaque types */
struct osi_coex_funcs_t;
struct os_mempool;
struct os_mempool_ext;
struct os_mbuf;
struct ext_funcs_t;
struct npl_funcs_t;

enum os_error {
	OS_OK = 0
};
typedef enum os_error os_error_t;

/* Function pointer types */
typedef void (*workitem_handler_t)(void *);
typedef struct esp_vhci_host_callback esp_vhci_host_callback_t;
typedef int (*esp_hci_internal_rx_cmd_fn)(uint8_t *cmd, void *arg);
typedef int (*esp_hci_internal_rx_acl_fn)(struct os_mbuf *om, void *arg);
typedef int (*os_mempool_put_fn)(struct os_mempool_ext *ome, void *data, void *arg);
struct ble_npl_count_info_t;

typedef enum {
	EMPTY_ENUM = 0,
} disc_duplicate_mode_t;

void r_filter_duplicate_mode_enable(disc_duplicate_mode_t mode)
{
	(void)mode;
}

void r_filter_duplicate_mode_disable(disc_duplicate_mode_t mode)
{
	(void)mode;
}

void r_filter_duplicate_set_ring_list_max_num(uint32_t max_num)
{
	(void)max_num;
}

void r_scan_duplicate_cache_refresh_set_time(uint32_t period_time)
{
	(void)period_time;
}

int r_ble_controller_deinit(void)
{
	return 0;
}

int r_ble_controller_enable(uint8_t mode)
{
	(void)mode;
	return 0;
}

int r_ble_controller_disable(void)
{
	return 0;
}

int esp_register_ext_funcs(struct ext_funcs_t *funcs)
{
	(void)funcs;
	return 0;
}

void esp_unregister_ext_funcs(void)
{
}

int r_esp_ble_ll_set_public_addr(const uint8_t *addr)
{
	(void)addr;
	return 0;
}

int esp_register_npl_funcs(struct npl_funcs_t *p_npl_func)
{
	(void)p_npl_func;
	return 0;
}

void esp_unregister_npl_funcs(void)
{
}

uint32_t r_os_cputime_get32(void)
{
	return 0;
}

uint32_t r_os_cputime_ticks_to_usecs(uint32_t ticks)
{
	(void)ticks;
	return 0;
}

#if !defined(CONFIG_SOC_SERIES_ESP32C2)
void r_ble_lll_rfmgmt_set_sleep_cb(void *s_cb, void *w_cb, void *s_arg, void *w_arg,
				   uint32_t us_to_enabled)
{
	(void)s_cb;
	(void)w_cb;
	(void)s_arg;
	(void)w_arg;
	(void)us_to_enabled;
}
#endif

void r_ble_rtc_wake_up_state_clr(void)
{
}

void r_ble_ll_customize_peer_sca_set(uint16_t peer_sca)
{
	(void)peer_sca;
}

int r_ble_txpwr_set(esp_ble_enhanced_power_type_t power_type, uint16_t handle, int power_level)
{
	(void)power_type;
	(void)handle;
	(void)power_level;
	return 0;
}

int r_ble_txpwr_get(esp_ble_enhanced_power_type_t power_type, uint16_t handle)
{
	(void)power_type;
	(void)handle;
	return 0;
}

int r_ble_get_npl_element_info(esp_bt_controller_config_t *cfg,
			       struct ble_npl_count_info_t *npl_info)
{
	(void)cfg;
	(void)npl_info;
	return 0;
}

int base_stack_initEnv(void)
{
	return 0;
}

void base_stack_deinitEnv(void)
{
}

int base_stack_enable(void)
{
	return 0;
}

void base_stack_disable(void)
{
}

int conn_stack_initEnv(void)
{
	return 0;
}

void conn_stack_deinitEnv(void)
{
}

int conn_stack_enable(void)
{
	return 0;
}

void conn_stack_disable(void)
{
}

int adv_stack_initEnv(void)
{
	return 0;
}

void adv_stack_deinitEnv(void)
{
}

int adv_stack_enable(void)
{
	return 0;
}

void adv_stack_disable(void)
{
}

int extAdv_stack_initEnv(void)
{
	return 0;
}

void extAdv_stack_deinitEnv(void)
{
}

int extAdv_stack_enable(void)
{
	return 0;
}

void extAdv_stack_disable(void)
{
}

int scan_stack_initEnv(void)
{
	return 0;
}

void scan_stack_deinitEnv(void)
{
}

int scan_stack_enable(void)
{
	return 0;
}

void scan_stack_disable(void)
{
}

int sync_stack_initEnv(void)
{
	return 0;
}

void sync_stack_deinitEnv(void)
{
}

int sync_stack_enable(void)
{
	return 0;
}

void sync_stack_disable(void)
{
}

void mmgmt_enableRxbufOptFeature(void)
{
}

void r_ble_hci_trans_cfg_hs(esp_hci_internal_rx_cmd_fn *evt_cb, void *evt_arg,
			    esp_hci_internal_rx_acl_fn *acl_cb, void *acl_arg)
{
	(void)evt_cb;
	(void)evt_arg;
	(void)acl_cb;
	(void)acl_arg;
}

int r_ble_hci_trans_hs_acl_tx(struct os_mbuf *om)
{
	(void)om;
	return 0;
}

int r_ble_hci_trans_hs_cmd_tx(uint8_t *cmd)
{
	(void)cmd;
	return 0;
}

uint8_t *r_ble_hci_trans_buf_alloc(int type)
{
	(void)type;
	return NULL;
}

void r_ble_hci_trans_buf_free(uint8_t *buf)
{
	(void)buf;
}

int r_ble_hci_trans_set_acl_free_cb(os_mempool_put_fn *cb, void *arg)
{
	(void)cb;
	(void)arg;
	return 0;
}

int r_ble_ll_hci_ev_hw_err(uint8_t hw_err)
{
	(void)hw_err;
	return 0;
}

int r_ble_hci_trans_reset(void)
{
	return 0;
}

void esp_ble_hci_trans_init(uint8_t param)
{
	(void)param;
}

#if !defined(CONFIG_SOC_SERIES_ESP32H2)
void bt_bb_v2_init_cmplx(int print_version)
{
	(void)print_version;
}
#endif

int r_esp_ble_msys_init(uint16_t msys_size1, uint16_t msys_size2, uint16_t msys_cnt1,
			uint16_t msys_cnt2, uint8_t from_heap)
{
	(void)msys_size1;
	(void)msys_size2;
	(void)msys_cnt1;
	(void)msys_cnt2;
	(void)from_heap;
	return 0;
}

void r_esp_ble_msys_deinit(void)
{
}
int ble_osi_coex_funcs_register(struct osi_coex_funcs_t *coex_funcs)
{
	(void)coex_funcs;
	return 0;
}
void esp_ble_unregister_bb_funcs(void)
{
}
int esp_ble_register_bb_funcs(void)
{
	return 0;
}
char *ble_controller_get_compile_version(void)
{
	return "dummy_compile_version";
}
int r_ble_controller_init(esp_bt_controller_config_t *cfg)
{
	(void)cfg;
	return 0;
}
void r_swap_in_place(void *buf, int len)
{
	(void)buf;
	(void)len;
}
void r_swap_buf(uint8_t *dst, const uint8_t *src, int len)
{
	(void)dst;
	(void)src;
	(void)len;
}
os_error_t r_os_mempool_init(struct os_mempool *mp, uint16_t blocks, uint32_t block_size,
			     void *membuf, const char *name)
{
	(void)mp;
	(void)blocks;
	(void)block_size;
	(void)membuf;
	(void)name;
	return OS_OK;
}
struct os_mbuf *r_os_msys_get_pkthdr(uint16_t dsize, uint16_t user_hdr_len)
{
	(void)dsize;
	(void)user_hdr_len;
	return NULL;
}
int r_os_mbuf_append(struct os_mbuf *m, const void *, uint16_t)
{
	(void)m;
	(void)NULL;
	(void)0;
	return 0;
}
int r_os_mbuf_copydata(const struct os_mbuf *m, int off, int len, void *dst)
{
	(void)m;
	(void)off;
	(void)len;
	(void)dst;
	return 0;
}
int r_os_mbuf_free_chain(struct os_mbuf *om)
{
	(void)om;
	return 0;
}
#endif /* CONFIG_SOC_SERIES_ESP32C2 || CONFIG_SOC_SERIES_ESP32C5 ||
          CONFIG_SOC_SERIES_ESP32C6 || CONFIG_SOC_SERIES_ESP32H2 */

#if defined(CONFIG_SOC_SERIES_ESP32C2)

int esp_ble_rom_func_ptr_init_all(void)
{
	return 0;
}

int esp_ble_ll_set_public_addr(const uint8_t *addr)
{
	(void)addr;
	return 0;
}

int ble_get_npl_element_info(esp_bt_controller_config_t *cfg,
			       struct ble_npl_count_info_t *npl_info)
{
	(void)cfg;
	(void)npl_info;
	return 0;
}

int ble_controller_init(esp_bt_controller_config_t *cfg)
{
	(void)cfg;
	return 0;
}

int ble_controller_deinit(void)
{
	return 0;
}

int ble_controller_enable(uint8_t mode)
{
	(void)mode;
	return 0;
}

int ble_controller_disable(void)
{
	return 0;
}

#endif /* CONFIG_SOC_SERIES_ESP32C2 */

#if defined(CONFIG_SOC_SERIES_ESP32H2) || defined(CONFIG_SOC_SERIES_ESP32C5) || \
	defined(CONFIG_SOC_SERIES_ESP32C6) || defined(CONFIG_SOC_SERIES_ESP32C61)

uint32_t bt_bb_get_rssi_comp(void)
{
	return 0;
}

void bt_bb_set_zb_tx_on_delay(uint16_t time)
{
	(void)time;
}

int esp_ble_controller_lib_check(void)
{
	return 0;
}

int dtm_stack_initEnv(void)
{
	return 0;
}

void dtm_stack_deinitEnv(void)
{
}

int dtm_stack_enable(void)
{
	return 0;
}

void dtm_stack_disable(void)
{
}

int ble_single_env_init(void)
{
	return 0;
}

void ble_single_env_deinit(void)
{
}

int ble_single_init(void)
{
	return 0;
}

void ble_single_deinit(void)
{
}

int pawrBcast_stack_initEnv(void)
{
	return 0;
}

void pawrBcast_stack_deinitEnv(void)
{
}

int pawrBcast_stack_enable(void)
{
	return 0;
}

void pawrBcast_stack_disable(void)
{
}

int pawrSync_stack_initEnv(void)
{
	return 0;
}

void pawrSync_stack_deinitEnv(void)
{
}

int pawrSync_stack_enable(void)
{
	return 0;
}

void pawrSync_stack_disable(void)
{
}

#endif /* CONFIG_SOC_SERIES_ESP32H2 || CONFIG_SOC_SERIES_ESP32C5 ||
	  CONFIG_SOC_SERIES_ESP32C6 || CONFIG_SOC_SERIES_ESP32C61 */

#if defined(CONFIG_SOC_SERIES_ESP32H2)

void bt_bb_v2_init_cmplx(uint8_t i)
{
	(void)i;
}

void r_esp_ble_rtc_ticks_delay(uint32_t ticks)
{
	(void)ticks;
}

#endif /* CONFIG_SOC_SERIES_ESP32H2 */

#if defined(CONFIG_SOC_SERIES_ESP32S31)

struct os_mbuf;

const char *ble_controller_get_compile_version(void)
{
	return "dummy_version";
}

const char *r_btdm_get_compile_version(void)
{
	return "dummy_version";
}

void bt_bb_v2_init_cmplx(uint8_t i)
{
	(void)i;
}

int esp_ble_register_bb_funcs(void)
{
	return 0;
}

int esp_ble_unregister_bb_funcs(void)
{
	return 0;
}

int esp_register_ext_funcs(void *funcs)
{
	(void)funcs;
	return 0;
}

void esp_unregister_ext_funcs(void)
{
}

int r_base_stack_initEnv(void)
{
	return 0;
}

int r_base_stack_deinitEnv(void)
{
	return 0;
}

int r_base_stack_enable(void)
{
	return 0;
}

void r_base_stack_disable(void)
{
}

int r_iso_stack_initEnv(void)
{
	return 0;
}

void r_iso_stack_deinitEnv(void)
{
}

int r_iso_stack_enable(void)
{
	return 0;
}

void r_iso_stack_disable(void)
{
}

int r_gapFinder_stack_enable(void)
{
	return 0;
}

void r_gapFinder_stack_disable(void)
{
}

void r_ble_iso_trans_cfg_hs(void *iso_cb, void *iso_arg)
{
	(void)iso_cb;
	(void)iso_arg;
}

int r_ble_hci_trans_hs_iso_tx(const uint8_t *data, uint16_t length, void *arg)
{
	(void)data;
	(void)length;
	(void)arg;
	return 0;
}

int r_conn_stack_initEnv(void)
{
	return 0;
}

void r_conn_stack_deinitEnv(void)
{
}

int r_conn_stack_enable(void)
{
	return 0;
}

void r_conn_stack_disable(void)
{
}

int r_ble_controller_init(void *cfg)
{
	(void)cfg;
	return 0;
}

int r_ble_controller_deinit(void)
{
	return 0;
}

void r_ble_hci_trans_buf_free(uint8_t *buf)
{
	(void)buf;
}

void r_ble_hci_trans_cfg_hs(void *evt_cb, void *evt_arg, void *acl_cb, void *acl_arg)
{
	(void)evt_cb;
	(void)evt_arg;
	(void)acl_cb;
	(void)acl_arg;
}

int r_ble_hci_trans_hs_acl_tx(struct os_mbuf *om)
{
	(void)om;
	return 0;
}

int r_ble_ll_get_npl_element_info(void *cfg, void *elem)
{
	(void)cfg;
	(void)elem;
	return 0;
}

int r_ble_txpwr_get(esp_ble_enhanced_power_type_t power_type, uint16_t handle)
{
	(void)power_type;
	(void)handle;
	return 0;
}

int r_ble_txpwr_set(esp_ble_enhanced_power_type_t power_type, uint16_t handle, int power_level)
{
	(void)power_type;
	(void)handle;
	(void)power_level;
	return 0;
}

uint16_t r_btdm_get_le16(const void *buf)
{
	(void)buf;
	return 0;
}

void r_btdm_swap_in_place(void *buf, int len)
{
	(void)buf;
	(void)len;
}

void r_btdm_swap_buf(uint8_t *dst, const uint8_t *src, int len)
{
	(void)dst;
	(void)src;
	(void)len;
}

int r_btdm_hal_rtc_freq_set(uint64_t freq)
{
	(void)freq;
	return 0;
}

int r_btdm_hci_fc_env_init(void)
{
	return 0;
}

void r_btdm_hci_fc_env_deinit(void)
{
}

int r_btdm_hci_fc_enable(void)
{
	return 0;
}

void r_btdm_hci_fc_disable(void)
{
}

void *r_btdm_hci_trans_buf_alloc(uint8_t type, uint16_t handle)
{
	(void)type;
	(void)handle;
	return NULL;
}

void r_btdm_hci_trans_buf_free(void *buf)
{
	(void)buf;
}

int r_btdm_hci_trans_register_tx(void *tx_func, bool async)
{
	(void)tx_func;
	(void)async;
	return 0;
}

int r_btdm_hci_trans_rx(void *pkt)
{
	(void)pkt;
	return 0;
}

int r_btdm_os_mempool_init(void *cfg)
{
	(void)cfg;
	return 0;
}

int r_btdm_task_init(void *cfg)
{
	(void)cfg;
	return 0;
}

void r_btdm_task_deinit(void)
{
}

int r_btdm_task_enable(void)
{
	return 0;
}

void r_btdm_task_disable(void)
{
}

void r_btdm_task_shutdown(void)
{
}

int r_esp_ble_ll_set_public_addr(const uint8_t *addr)
{
	(void)addr;
	return 0;
}

int r_esp_ble_msys_init(uint16_t size1, uint16_t size2, uint16_t cnt1, uint16_t cnt2,
			uint8_t from_heap)
{
	(void)size1;
	(void)size2;
	(void)cnt1;
	(void)cnt2;
	(void)from_heap;
	return 0;
}

void r_esp_ble_msys_deinit(void)
{
}

void r_filter_duplicate_mode_enable(int mode)
{
	(void)mode;
}

void r_filter_duplicate_mode_disable(int mode)
{
	(void)mode;
}

void r_filter_duplicate_set_ring_list_max_num(uint32_t max)
{
	(void)max;
}

void r_scan_duplicate_cache_refresh_set_time(uint32_t period_time)
{
	(void)period_time;
}

int r_os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len)
{
	(void)om;
	(void)data;
	(void)len;
	return 0;
}

int r_os_mbuf_copydata(const struct os_mbuf *om, int off, int len, void *dst)
{
	(void)om;
	(void)off;
	(void)len;
	(void)dst;
	return 0;
}

int r_os_mbuf_free_chain(struct os_mbuf *om)
{
	(void)om;
	return 0;
}

struct os_mbuf *r_os_msys_get_pkthdr(uint16_t dsize, uint16_t user_hdr_len)
{
	(void)dsize;
	(void)user_hdr_len;
	return NULL;
}

void r_sched_txn_bredrIsEnabled(bool enable)
{
	(void)enable;
}

const char *co_orca_get_git_version_str(void)
{
	return "dummy_version";
}

int bredr_ctrl_feat_sync_en(void)
{
	return 0;
}

int bredr_ctrl_feat_coex_en(void)
{
	return 0;
}

int bredr_controller_init(void *cfg)
{
	(void)cfg;
	return 0;
}

void bredr_controller_deinit(void)
{
}

void bredr_register_setup_callback(void *cbk)
{
	(void)cbk;
}

void bredr_register_ext_dep_callback(void *cbk)
{
	(void)cbk;
}

int bredr_register_crypto_funcs(void *ops)
{
	(void)ops;
	return 0;
}

int bredr_register_bb_funcs(void *ops)
{
	(void)ops;
	return 0;
}

bool bredr_tx_cca_fifo_empty(void)
{
	return true;
}

bool bredr_tx_cca_fifo_full(void)
{
	return false;
}

uint32_t bredr_tx_cca_fifo_count(void)
{
	return 0;
}

uint32_t bredr_tx_cca_fifo_read(void)
{
	return 0;
}

void bredr_tx_cca_fifo_reset(void)
{
}

void bredr_tx_cca_period(uint32_t ru_time, uint32_t cca_time)
{
	(void)ru_time;
	(void)cca_time;
}

void bredr_tx_cca_set(uint32_t enable, uint32_t thresh_low, uint32_t power_drop_0,
		      uint32_t power_high_0, uint32_t power_low_0, uint32_t thresh_high_en,
		      uint32_t thresh_high, uint32_t power_drop1, uint32_t power_high_1,
		      uint32_t power_low_1)
{
	(void)enable;
	(void)thresh_low;
	(void)power_drop_0;
	(void)power_high_0;
	(void)power_low_0;
	(void)thresh_high_en;
	(void)thresh_high;
	(void)power_drop1;
	(void)power_high_1;
	(void)power_low_1;
}

void bredr_set_tx_on_delay(uint32_t delay_us)
{
	(void)delay_us;
}

int bredr_hci_trans_acl_rx(void *pkt)
{
	(void)pkt;
	return 0;
}

int bredr_hci_trans_sync_rx(void *pkt)
{
	(void)pkt;
	return 0;
}

void bredr_hci_trans_register_tx(void *acl_tx_func, void *sync_tx_func, void *evt_tx_func)
{
	(void)acl_tx_func;
	(void)sync_tx_func;
	(void)evt_tx_func;
}

void bredr_hci_trans_acl_tx_done(void *pkt)
{
	(void)pkt;
}

void bredr_hci_trans_sync_tx_done(void *pkt)
{
	(void)pkt;
}

void bredr_hci_trans_evt_tx_done(void *pkt)
{
	(void)pkt;
}

int bredr_hci_trans_acl_free(void *pkt)
{
	(void)pkt;
	return 0;
}

int bredr_hci_trans_sync_free(void *pkt)
{
	(void)pkt;
	return 0;
}

int bredr_hci_trans_evt_free(void *pkt)
{
	(void)pkt;
	return 0;
}

#endif /* CONFIG_SOC_SERIES_ESP32S31 */
