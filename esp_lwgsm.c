/**
 * @file esp_lwgsm.c
 * @author Rafael de la Rosa Vidal (derosa.rafael@gmail.com)
 * @brief API functions over LWGSM library adapted to SIM7080G
 * @version 0.1
 * @date 2022-12-17
 * 
 * @copyright Copyright (c) 2022
 * 
 */

/* LWGSM includes */
#include "lwgsm/lwgsm_netconn.h"
#include "lwgsm/lwgsm_network_api.h"
#include "lwgsm/lwgsm_certs.h"
#include "lwgsm/lwgsm_mem.h"

/* ESP IDF includes */
#include "esp_log.h"

/* Utils */
#include "sim_manager.h"
#include "network_utils.h"
#include "operator_utils.h"

/* AWS provisioning */
#include "aws_provisioning.h"

/* Own include */
#include "esp_lwgsm.h"

/*******************************************************************************
 * 
 * Defines
 * 
*******************************************************************************/

#define ESP_LWGSM_MBEDTLS_ERR_NET_INVALID_CONTEXT   -0x0045
#define ESP_LWGSM_MBEDTLS_ERR_NET_SEND_FAILED       -0x004E
#define ESP_LWGSM_MBEDTLS_ERR_NET_RECV_FAILED       -0x004C
#define ESP_LWGSM_MBEDTLS_ERR_SSL_WANT_READ         -0x6900

#define CHECK_LWGSMOK(x)    do{ if((x) != lwgsmOK){ return -1; }} while(0)

/* Network attach retries in prv_esp_lwgsm_init: ~1 min before giving up */
#define ESP_LWGSM_ATTACH_MAX_ATTEMPTS       12
#define ESP_LWGSM_ATTACH_RETRY_DELAY_MS     5000

/* Registration wait in prv_esp_lwgsm_init before the PDP context is set up */
#define ESP_LWGSM_REG_WAIT_MAX_MS           60000
#define ESP_LWGSM_REG_POLL_MS               1000

/*******************************************************************************
 * 
 * Typedefs, enums and structs
 * 
*******************************************************************************/

typedef struct esp_lwgsm_mbedtls_net_context
{
    int fd;             /**< The underlying file descriptor                 */
} esp_lwgsm_mbedtls_net_context_t;

/*******************************************************************************
 * 
 * Static variables
 * 
*******************************************************************************/

static const char* TAG = "ESP_LWGSM";

static uint8_t initFlag = 0;
static lwgsm_sim_state_t simState;
static lwgsm_netconn_p pClient;
static lwgsm_pbuf_p pbuf;
/* RX cursor for the in-flight pbuf. File-scope so esp_lwgsm_close can
 * release a partially-consumed pbuf and reset the cursor when the peer
 * tears down the connection mid-read. */
static int rx_offset;
static int rx_pbuf_tot_len;

/*******************************************************************************
 * 
 * Private function prototypes
 * 
*******************************************************************************/

static lwgsmr_t esp_lwgsm_event_cb(lwgsm_evt_t* evt);
static lwgsm_evt_fn esp_lwgsm_user_cb;
static esp_err_t prv_esp_lwgsm_init(lwgsm_evt_fn evt_func, uint8_t reinit);
static esp_err_t prv_esp_lwgsm_wait_registered(void);

/*******************************************************************************
 * 
 * Public function bodies
 * 
*******************************************************************************/

/**
 * \brief           Initialize the LWGSM stack, reset the GSM module, unlock SIM card and attach to operator network
 * \return          \ref lwgsmOK on success, member of \ref lwgsmr_t otherwise
 */
esp_err_t esp_lwgsm_init(lwgsm_evt_fn evt_func)
{
    return prv_esp_lwgsm_init(evt_func, 0);
}

/**
 * \brief           Reset the GSM module, unlock SIM card and attach to operator network
 * \return          \ref lwgsmOK on success, member of \ref lwgsmr_t otherwise
 */
esp_err_t esp_lwgsm_reinit()
{
    return prv_esp_lwgsm_init(NULL, 1);
}

/**
 * @brief Reset the GSM module
 * 
 * @return esp_err_t ESP_OK if success, ESP_FAIL otherwise
 */
esp_err_t esp_lwgsm_reset_sw()
{
    lwgsmr_t ret = lwgsmOK;
    /* Bounded AT probing after reset: lwgsm_check_at uses a 500 ms command
     * timeout, so this allows ~30 s for the modem to come back. The previous
     * unbounded loop trapped the caller (the connection monitor's event task)
     * forever when the modem stopped answering — returning ESP_FAIL instead
     * lets the caller's retry path issue a fresh hardware reset. */
    int attempts = 60;

    /* Direct detach, not lwgsm_network_request_detach(): see the attach in
     * prv_esp_lwgsm_init(). Best effort only: the CFUN reset below drops the
     * PDP context anyway, and gating the reset on a detach that fails (it
     * does when the cell is gone, which is when we get here) left the modem
     * un-reset and the network down. */
    if(lwgsm_network_is_attached()){
        ret = lwgsm_network_detach(NULL, NULL, 1);
        if(ret != lwgsmOK){
            ESP_LOGW(TAG, "Detach before reset failed (%d). Resetting anyway.", (int)ret);
        }
    }

    ret = lwgsm_reset(NULL, NULL, 1);
    do{
        ret = lwgsm_check_at(1);
    }while(ret != lwgsmOK && --attempts > 0);
    if(ret != lwgsmOK){
        ESP_LOGE(TAG, "Modem not answering AT after reset.");
        return ESP_FAIL;
    }
    ret = lwgsm_config_module(NULL, NULL, 1);

    return ret == lwgsmOK ? ESP_OK : ESP_FAIL;
}

/**
 * \brief           Check that the cellular link can carry a connection
 *
 * Refreshes the registration (AT+CEREG?) and reads the signal (AT+CSQ). The
 * refresh also updates lwgsm's cached status, so a loss the modem did not
 * report raises LWGSM_EVT_NETWORK_REG_CHANGED (and DETACHED through the
 * parser's CGATT? check) for the application to act on.
 * \return          ESP_OK if registered, attached and with a measurable signal;
 *                  ESP_ERR_INVALID_STATE otherwise (or ESP_FAIL if the modem
 *                  does not answer the registration or signal query)
 */
esp_err_t esp_lwgsm_check_link(void)
{
    lwgsm_network_reg_status_t status;
    int16_t rssi = 0;

    if (lwgsm_network_update_reg_status(NULL, NULL, 1) != lwgsmOK) {
        ESP_LOGW(TAG, "Link check: modem did not answer AT+CEREG?.");
        return ESP_FAIL;
    }
    status = lwgsm_network_get_reg_status();
    if (status != LWGSM_NETWORK_REG_STATUS_CONNECTED &&
        status != LWGSM_NETWORK_REG_STATUS_CONNECTED_ROAMING) {
        ESP_LOGW(TAG, "Link check: not registered (status %d).", (int)status);
        return ESP_ERR_INVALID_STATE;
    }
    if (!lwgsm_network_is_attached()) {
        ESP_LOGW(TAG, "Link check: not attached.");
        return ESP_ERR_INVALID_STATE;
    }
    if (lwgsm_network_rssi(&rssi, NULL, NULL, pdTRUE) != lwgsmOK) {
        ESP_LOGW(TAG, "Link check: modem did not answer AT+CSQ.");
        return ESP_FAIL;
    }
    /* AT+CSQ 99 ("not known or not detectable") is reported as 0 */
    if (rssi == 0) {
        ESP_LOGW(TAG, "Link check: no signal (AT+CSQ 99) although registered.");
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

/**
 * \brief           Creates a TCP connection to a specified host and port
 * \param[in]       fd: Socket handler. The number of the 'lwgsm_conn_t' to use
 * \param[in]       host: The host address
 * \param[in]       port: The connection port
 * \param[in]       block: Status whether command should be blocking or not
 * \return          \ref ESP_OK on success, member of \ref esp_err_t otherwise
 */
esp_err_t esp_lwgsm_connect(int* fd, const char* host, int port, uint8_t block)
{
    esp_err_t res;
    lwgsmr_t ret = lwgsmERR;

    /* Single-connection invariant: refuse to overwrite a live pClient.
     * Caller must call esp_lwgsm_close() before reconnecting. */
    if (pClient != NULL) {
        ESP_LOGW(TAG, "esp_lwgsm_connect: pClient already non-NULL; refusing to overwrite. "
                       "Call esp_lwgsm_close() first.");
        if (fd != NULL) {
            *fd = -1;
        }
        return ESP_ERR_INVALID_STATE;
    }

    /* Fail fast when the link cannot carry a connection: a TCP open on a
     * dead link blocks for the 60 s CAOPEN timeout, and the MQTT layer tries
     * 5 times per round, so a coverage loss the modem never reports (no
     * +CEREG / +CGATT change: lwgsm still thinks registered and attached)
     * took ~10 min to escalate to a network reboot. */
    res = esp_lwgsm_check_link();
    if (res != ESP_OK) {
        if (fd != NULL) {
            *fd = -1;
        }
        return res;
    }

    pClient = lwgsm_netconn_new(LWGSM_NETCONN_TYPE_TCP);

    if (pClient == NULL) {
        ESP_LOGE(TAG, "esp_lwgsm_connect: lwgsm_netconn_new failed.");
        if (fd != NULL) {
            *fd = -1;
        }
        return ESP_FAIL;
    }

    ESP_LOGD(TAG, "Connecting to %s:%d", host, port);
    if (block) {
        ret = lwgsm_netconn_connect(pClient, host, port);
        if (ret == lwgsmOK) {
            ESP_LOGD(TAG, "TCP connection creation success.");
        } else {
            ESP_LOGE(TAG, "TCP connection creation error. Code %d", ret);
        }
    } else {
        ret = lwgsm_netconn_connect_async(pClient, host, port);
        if (ret == lwgsmOK) {
            ESP_LOGD(TAG, "Connection request sended.");
        } else {
            ESP_LOGE(TAG, "Connection request sending error. Code %d", ret);
        }
    }

    if (ret != lwgsmOK) {
        ESP_LOGE(TAG, "Error connecting server. Code %d", ret);
        /* Free the netconn we just allocated so we don't leak it across
         * retries. Mirror esp_lwgsm_close's delete + NULL pattern. */
        (void)lwgsm_netconn_delete(pClient);
        pClient = NULL;
        if (fd != NULL) {
            *fd = -1;
        }
        return ESP_FAIL;
    }

    if (fd != NULL) {
        *fd = lwgsm_netconn_getconnnum(pClient);
    }
    res = ESP_OK;
    return res;
}

/**
 * \brief           Close a connection
 * \param[in]       fd: Socket handler. The number of the 'lwgsm_conn_t' to use
 * \return          \ref ESP_OK on success, member of \ref esp_err_t otherwise
 */
esp_err_t esp_lwgsm_close(int fd)
{
    lwgsmr_t ret1, ret2;

    ESP_LOGI(TAG, "On connection closing...");

    if (pClient == NULL) {
        ESP_LOGW(TAG, "esp_lwgsm_close: pClient is NULL; nothing to close.");
        return ESP_ERR_INVALID_STATE;
    }

    int cur_fd = lwgsm_netconn_getconnnum(pClient);
    if (cur_fd != fd) {
        if (cur_fd < 0) {
            /* Underlying conn was cleared (e.g. by a modem reset while open).
             * Clean up the orphaned netconn and cached pbuf so future connects
             * are not permanently rejected with ESP_ERR_INVALID_STATE. */
            ESP_LOGW(TAG, "esp_lwgsm_close: netconn orphaned (fd=%d, cur_fd=%d); cleaning up.", fd, cur_fd);
            if (pbuf != NULL) {
                lwgsm_pbuf_free(pbuf);
                pbuf = NULL;
            }
            rx_offset = 0;
            rx_pbuf_tot_len = 0;
            (void)lwgsm_netconn_delete(pClient);
            pClient = NULL;
        }
        return -1;
    }

    /* Drop any unread RX pbuf still cached from the torn-down session.
     * Without this, the lwgsm_pbuf is orphaned (the netconn it belonged
     * to is about to be deleted), which leaks ~150 bytes per reconnect. */
    if (pbuf != NULL) {
        lwgsm_pbuf_free(pbuf);
        pbuf = NULL;
    }
    rx_offset = 0;
    rx_pbuf_tot_len = 0;

    ret1 = lwgsm_netconn_close(pClient);

    if(ret1 != lwgsmOK){
        ESP_LOGE(TAG, "Connection close error. Code %d", ret1);
    }else{
        ESP_LOGI(TAG, "Connection closed.");
    }

    ret2 = lwgsm_netconn_delete(pClient);
    if(ret2 != lwgsmOK){
        ESP_LOGE(TAG, "Connection delete error. Code %d", ret2);
    }

    pClient = NULL;

    return (ret1 == lwgsmOK && ret2 == lwgsmOK) ? 0 : -1;
}

/**
 * \brief           Send data over a connection stablished
 * \param[in]       fd: Socket handler. The number of the 'lwgsm_conn_t' to use
 * \param[in]       data: Pointer to data to send
 * \param[in]       datalen: Number of bytes to send
 * \param[in]       flags: (Not used) Added for compatibility purposes
 * \return          \ref Number of bytes sent, -1 in case of error or timeout
 */
int esp_lwgsm_send(int fd, const char* data, size_t datalen, int flags)
{
    lwgsmr_t ret;

    (void) flags;

    if (pClient == NULL) {
        return -1;
    }

    if(lwgsm_netconn_getconnnum(pClient) != fd){
        return -1;
    }

    if(!lwgsm_netconn_is_connected(pClient)){
        return -1;
    }

    ret = lwgsm_netconn_write(pClient, data, datalen);
    CHECK_LWGSMOK(ret);

    ret = lwgsm_netconn_flush(pClient);
    CHECK_LWGSMOK(ret);
    return datalen;
}

/**
 * \brief           Read data from a stablished connection
 * \param[in]       fd: Socket handler. The number of the 'lwgsm_conn_t' to use
 * \param[in]       data: Pointer to a buffer where the data is going to be stored
 * \param[in]       datalen: Number of bytes to receive at most
 * \param[in]       flags: (Not used) Added for compatibility purposes
 * \return          \ref Number of bytes read, -1 in case of error or timeout
 */
int esp_lwgsm_recv(int fd, char* data, size_t datalen, int flags)
{
    lwgsmr_t ret;
    int data_recv = -1;
    int to_copy = 0;

    (void) flags;

    if (pClient == NULL) {
        return -1;
    }

    if(lwgsm_netconn_getconnnum(pClient) != fd){
        ESP_LOGE(TAG, "Error getting the connection number.");
        return -1;
    }

    if(!lwgsm_netconn_is_connected(pClient)){
        ESP_LOGE(TAG, "The client is disconnected.");
        return -1;
    }

    if(pbuf == NULL){
#if LWGSM_SIM7080 && LWGSM_SIM7080_TCP_RECV_MANUAL
        /* Fetch a full modem-buffer chunk regardless of the caller's size;
         * the surplus stays cached in `pbuf` and feeds the subsequent small
         * reads (TLS 5-byte header / record body pattern) without extra
         * AT+CARECV round trips. */
        ret = lwgsm_netconn_receive_manual(pClient, &pbuf, LWGSM_SIM7080_TCP_RECV_LENGTH_MAX);
#else
        ret = lwgsm_netconn_receive(pClient, &pbuf);
#endif /* LWGSM_SIM7080 && LWGSM_SIM7080_TCP_RECV_MANUAL */
        if(ret == lwgsmTIMEOUT){
            return 0;
        }
        else if(ret != lwgsmOK){
            ESP_LOGE(TAG, "lwgsm_netconn_receive returns with code(%d).", ret);
            return -1;
        }
        rx_pbuf_tot_len = lwgsm_pbuf_length(pbuf, 1);
        rx_offset = 0;
    }

    if(pbuf != NULL){
        to_copy = LWGSM_MIN(rx_pbuf_tot_len, datalen);
        data_recv = lwgsm_pbuf_copy(pbuf, data, to_copy, rx_offset);
        rx_offset += data_recv;

        if(rx_offset == rx_pbuf_tot_len){
            lwgsm_pbuf_free(pbuf);
            rx_offset = 0;
            rx_pbuf_tot_len = 0;
            pbuf = NULL;
        }
    }

    if(data_recv != to_copy){
        ESP_LOGD(TAG,   "RECV: %d - QUERY: %d) ", data_recv, to_copy);
    }

    ESP_LOGD(TAG, "Returned %d / %d", data_recv, datalen);

    return data_recv;
}

/**
 * \brief           esp_lwgsm_send wrapper to be compatible with esp_mbedtls
 * \param[in]       ctx: Network context, see \ref 'esp_lwgsm_mbedtls_net_context_t'
 * \param[in]       data: Pointer to data to send
 * \param[in]       datalen: Number of bytes to receive at most
 * \return          \ref Number of bytes read, -1 in case of error or timeout
 */
int esp_lwgsm_mbedtls_send(void* ctx, const unsigned char* data, size_t datalen)
{
    int ret;
    int fd = ((esp_lwgsm_mbedtls_net_context_t *) ctx)->fd;

    if ( fd < 0 ) {
        return ( ESP_LWGSM_MBEDTLS_ERR_NET_INVALID_CONTEXT );
    }

    ret = esp_lwgsm_send(fd, (const char*) data, datalen, 0);
    if(ret < 0){
        return ( ESP_LWGSM_MBEDTLS_ERR_NET_SEND_FAILED );
    }
    return ( ret );
}

/**
 * \brief           esp_lwgsm_recv wrapper to be compatible with esp_mbedtls
 * \param[in]       ctx: Network context, see \ref 'esp_lwgsm_mbedtls_net_context_t'
 * \param[in]       data: Pointer to a buffer where the data is going to be stored
 * \param[in]       datalen: Number of bytes to receive at most
 * \return          \ref Number of bytes read, -1 in case of error or timeout
 */
int esp_lwgsm_mbedtls_recv(void* ctx, unsigned char* data, size_t datalen)
{
    int ret;
    int fd = ((esp_lwgsm_mbedtls_net_context_t *) ctx)->fd;

    if ( fd < 0 ) {
        return ( ESP_LWGSM_MBEDTLS_ERR_NET_INVALID_CONTEXT );
    }

    ret = esp_lwgsm_recv(fd, (char*) data, datalen, 0);

    if(ret < 0){
        return ( ESP_LWGSM_MBEDTLS_ERR_NET_RECV_FAILED );
    }
    else if(ret == 0){
        return ( ESP_LWGSM_MBEDTLS_ERR_SSL_WANT_READ );
    }
    return ( ret );
}

/**
 * \brief           Check if connection has been stablished for a time period
 * \param[in]       fd: Socket handler. The number of the 'lwgsm_conn_t' to use
 * \param[in]       timeout: Maximum time checking the connection
 * \return          \ref 1 if connected, 0 otherwise
 */
uint8_t esp_lwgsm_is_connected(int fd, uint32_t timeout)
{
    uint8_t connected;
    uint32_t attempts = 10;
    uint32_t interval = 0;

    /* pClient may legitimately be NULL after close or before connect.
     * Return 0 (not connected) instead of the previous `return -1` which
     * wrapped to 255 and was misread as `true` by callers like
     * esp_tls_lwgsm/esp_tls.c (`if(!esp_lwgsm_is_connected(...))`). */
    if (pClient == NULL) {
        return 0;
    }

    if (lwgsm_netconn_getconnnum(pClient) != fd) {
        return 0;
    }

    connected = lwgsm_netconn_is_connected(pClient);

    if (timeout > 0) {
        interval = timeout / attempts;
    } else {
        return connected;
    }

    while (!connected && (attempts > 0)) {
        connected = lwgsm_netconn_is_connected(pClient);
        lwgsm_delay(interval);
        --attempts;
    }

    return connected;
}

/**
 * @brief Perform an operator scan
 * 
 * @return esp_err_t ESP_OK if sucess, ESP_FAIL otherwise
 */
esp_err_t esp_lwgsm_oper_scan()
{
    lwgsmr_t ret;
    lwgsm_operator_t* operators;
    uint16_t operator_array_len = 10;
    size_t operators_len;

    operators = lwgsm_mem_malloc(operator_array_len*sizeof(lwgsm_operator_t));

    ret = lwgsm_operator_scan(operators, operator_array_len, &operators_len, NULL, NULL, 1);

    lwgsm_mem_free(operators);

    return ret == lwgsmOK ? ESP_OK : ESP_FAIL;
}

/**
 * @brief Set receive timeout
 * 
 * @param fd Socket handler. The number of the 'lwgsm_conn_t' to use
 * @param timeout Timeout to wait a for receive
 * @return int 
 */
int esp_lwgsm_set_recv_timeout(int fd, uint32_t timeout)
{
    if (pClient == NULL) {
        return -1;
    }

    if(lwgsm_netconn_getconnnum(pClient) != fd){
        return -1;
    }

    lwgsm_netconn_set_receive_timeout(pClient, timeout);

    return 0;
}

/**
 * @brief Get the RSSI 
 * 
 * @param rssi Pointer to return RSSI value
 * @return ESP_OK if success, ESP_FAIL otherwise 
 */
esp_err_t esp_lwgsm_get_rssi(int16_t* rssi)
{
    lwgsmr_t err;
    esp_err_t ret = ESP_OK;

    err = lwgsm_network_rssi(rssi, NULL, NULL, pdTRUE);

    if(err != lwgsmOK){
        ret = ESP_FAIL;
    }

    return ret;
}

esp_err_t esp_lwgsm_get_device_revision_cached(char** rev)
{
    lwgsmr_t err;
    esp_err_t ret = ESP_OK;

    err = lwgsm_device_get_cached_revision(rev);
    ESP_LOGI(TAG, "Device Identified %s", *rev);

    if(err != lwgsmOK){
        ret = ESP_FAIL;
    }

    return ret;
}

/*******************************************************************************
 * 
 * Private function bodies
 * 
*******************************************************************************/

/**
 * \brief           Event callback function for GSM stack
 * \param[in]       evt: Event information with data
 * \return          \ref lwgsmOK on success, member of \ref lwgsmr_t otherwise
 */
static lwgsmr_t esp_lwgsm_event_cb(lwgsm_evt_t* evt)
{
    char* report = NULL;

    switch (lwgsm_evt_get_type(evt)) {
        case LWGSM_EVT_INIT_FINISH: 
            ESP_LOGI(TAG, "Initialized.");
            break;
        case LWGSM_EVT_RESET:
            ESP_LOGI(TAG, "Reset complete.");
            break;
        case LWGSM_EVT_DEVICE_IDENTIFIED:
            ESP_LOGD(TAG, "Device identified.");
            break;
        case LWGSM_EVT_CMD_TIMEOUT:
            ESP_LOGW(TAG, "Operation timeout.");
            break;
        case LWGSM_EVT_NETWORK_REG_CHANGED:
            network_utils_process_reg_change(evt, &report);
            if(esp_lwgsm_user_cb != NULL) { esp_lwgsm_user_cb(evt); }
            break;
        case LWGSM_EVT_NETWORK_OPERATOR_CURRENT:
            network_utils_process_curr_operator(evt, &report);
            break;
        case LWGSM_EVT_SIGNAL_STRENGTH:
            network_utils_process_rssi(evt, &report);
            break;
        case LWGSM_EVT_SIM_STATE_CHANGED:
            process_sim_evt(evt, &report);
            simState = evt->evt.cpin.state;
            if(esp_lwgsm_user_cb != NULL) { esp_lwgsm_user_cb(evt); }
            break;
        case LWGSM_EVT_OPERATOR_SCAN:
            operator_utils_print_scan(evt);
            break;
        case LWGSM_EVT_NETWORK_ATTACHED:
            ESP_LOGI(TAG, "Operator network attached.");
            if(esp_lwgsm_user_cb != NULL) { esp_lwgsm_user_cb(evt); }
            break;
        case LWGSM_EVT_NETWORK_DETACHED:
            ESP_LOGW(TAG, "Operator network detached.");
            if(esp_lwgsm_user_cb != NULL) { esp_lwgsm_user_cb(evt); }
            break;
        default:
            ESP_LOGI(TAG, "CB called but not captured. Event: %d", lwgsm_evt_get_type(evt));
            break;
    }

    if(report != NULL) {
        ESP_LOGI(TAG, "%s", report);
        lwgsm_mem_free(report);
        report = NULL;
    }

    return lwgsmOK;
}

/**
 * \brief           Initialize the LWGSM stack, unlock SIM card and attach to operator network
 * \param[in]       reinit: Flag to indicate if the function should initialize or reinitialize
 * \return          \ref lwgsmOK on success, member of \ref lwgsmr_t otherwise
 */
/**
 * \brief           Wait, bounded, until the modem is registered on the network
 *
 * Polls the EPS registration (AT+CEREG?) rather than trusting the URC alone:
 * the URC only reports changes, and a modem that registered before URCs were
 * enabled after its reset sends none.
 * \return          ESP_OK once registered (home or roaming), ESP_FAIL after
 *                  ESP_LWGSM_REG_WAIT_MAX_MS so the caller retries (with a
 *                  modem reset from esp_lwgsm_reinit; from esp_lwgsm_init on
 *                  first boot the retry goes straight back to waiting)
 */
static esp_err_t prv_esp_lwgsm_wait_registered(void)
{
    lwgsm_network_reg_status_t status = LWGSM_NETWORK_REG_STATUS_SIM_ERR;
    uint32_t start = esp_log_timestamp();
    uint32_t waited = 0;

    for(;;){
        lwgsmr_t ret = lwgsm_network_update_reg_status(NULL, NULL, 1);
        /* After the query: it can block up to its own timeout (10 s) */
        waited = esp_log_timestamp() - start;
        if(ret == lwgsmOK){
            status = lwgsm_network_get_reg_status();
            if(status == LWGSM_NETWORK_REG_STATUS_CONNECTED ||
               status == LWGSM_NETWORK_REG_STATUS_CONNECTED_ROAMING){
                ESP_LOGI(TAG, "Registered on the network (status %d) after %u ms.",
                         (int)status, (unsigned)waited);
                return ESP_OK;
            }
        }
        if(waited + ESP_LWGSM_REG_POLL_MS >= ESP_LWGSM_REG_WAIT_MAX_MS){
            break;
        }
        lwgsm_delay(ESP_LWGSM_REG_POLL_MS);
    }

    ESP_LOGE(TAG, "Not registered on the network after %u ms (status %d).",
             (unsigned)waited, (int)status);
    return ESP_FAIL;
}

static esp_err_t prv_esp_lwgsm_init(lwgsm_evt_fn evt_func, uint8_t reinit)
{
    lwgsmr_t ret;
    esp_err_t res;
    char* apn_name;
    char* pdp_address;

    if(!initFlag){
        ret = lwgsm_init(esp_lwgsm_event_cb, 1);
        if(evt_func != NULL){
            esp_lwgsm_user_cb = evt_func;
        }else{
            esp_lwgsm_user_cb = NULL;
        }
        if(ret != lwgsmOK){
            initFlag = 0;
            ESP_LOGE(TAG, "Cannot initialize.\r\n");
            return ret;
        }
        else{
            initFlag = 1;
        }
    }else{
        ESP_LOGW(TAG, "ESP_LWGSM library already initialized...");
    }
    
    if(reinit){
        /* State the reset starts from: attached=0 here means the cell dropped
         * the attach on its own (no detach will be sent before the reset). */
        ESP_LOGI(TAG, "Reset GSM module (attached=%u, reg status=%d)...",
                 (unsigned)lwgsm_network_is_attached(), (int)lwgsm_network_get_reg_status());
        lwgsm_reset_hw(1000, 1);
        ret = esp_lwgsm_reset_sw();
        if(ret != lwgsmOK){
            ESP_LOGE(TAG, "Cannot reset.\r\n");
            return ret;
        }
    }

    /* Check SIM state and enter pin if needed */
    if(simState == LWGSM_SIM_STATE_PIN){
        if (configure_sim_card()) {
            ESP_LOGD(TAG, "SIM card configured.");
            lwgsm_delay(10000);
        } else {
            ESP_LOGE(TAG, "Cannot configure SIM card! Is it inserted, pin valid and not under PUK? Closing down...");
            return lwgsmERR;
        }
    }

    /* The PDP context (AT+CGACT) is refused until the modem is registered,
     * which after a reset takes from under a second to several: wait for it
     * instead of failing "Cannot set APN credentials" and costing the caller
     * another modem reset. */
    res = prv_esp_lwgsm_wait_registered();
    if(res != ESP_OK){ return res; }

    /* One signal reading, for the log only, once registered. This used to
     * loop before the registration wait until the reading was non-zero, with
     * no bound: with no coverage (AT+CSQ 99, read as 0) the bring-up stuck
     * there until the task watchdog, where neither the caller's retries nor
     * its dwell watchdog could run. The bounded wait above covers "no
     * network"; reading after it also avoids AT+CSQ's 120 s timeout on a
     * modem that froze between first-boot retries. */
    (void)lwgsm_network_rssi(NULL, NULL, NULL, pdTRUE);

    ret = aws_prov_get_gsm_settings(&apn_name, &pdp_address);
    if(ret != ESP_OK){ return ret; }

    ESP_LOGI(TAG, "Setting APN: %s", apn_name);

    ret = lwgsm_network_request_define_pdp_context(ESP_LWGSM_PDP_INDEX, LWGSM_PDP_TYPE_IP, apn_name, pdp_address, LWGSM_APN_D_COMP_OFF,
                LWGSM_APN_H_COMP_OFF, false, true);
    vPortFree(apn_name);
    vPortFree(pdp_address);
    if(ret != lwgsmOK){
        ESP_LOGE(TAG, "Cannot set APN credentials.\r\n");
        return ret;
    }

    /* Direct attach (CGATT? -> CGNAPN -> CNCFG -> CNACT), never the
     * refcounted lwgsm_network_request_attach(). Its static counter survives
     * a modem reset: once the cell dropped the attach on its own (is_attached
     * cleared, counter still 1), every later request returned OK without
     * sending CNACT, so after each reset the APP network stayed down, every
     * CAOPEN failed and only a chip reset recovered. This file is the only
     * user of the network, so the counter served nobody.
     *
     * Bounded: on failure return so the caller retries on its own schedule
     * (the connection monitor answers a failed network reboot with another
     * one, which resets the modem) instead of spinning here, where its dwell
     * watchdog cannot run. */
    int attach_attempts = ESP_LWGSM_ATTACH_MAX_ATTEMPTS;
    do{
        ret = lwgsm_network_attach(NULL, NULL, NULL, NULL, NULL, 1);
        if(ret != lwgsmOK && --attach_attempts > 0){
            lwgsm_delay(ESP_LWGSM_ATTACH_RETRY_DELAY_MS);
        }
    } while(ret != lwgsmOK && attach_attempts > 0);

    if(ret != lwgsmOK){
        ESP_LOGE(TAG, "Network attach failed %d times (last %d).", ESP_LWGSM_ATTACH_MAX_ATTEMPTS, (int)ret);
    }

    res = ret == lwgsmOK ? ESP_OK : ESP_FAIL;

    return res;
}