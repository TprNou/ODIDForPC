#include <stdint.h>

/**
 * @brief 接收数据包的无线元数据头
 * 这是所有混杂模式RX回调缓冲区开头的公共头部
 */
typedef struct
{
    signed rssi : 8;           /**< 数据包的接收信号强度指示(RSSI)，单位：dBm */
    unsigned rate : 5;         /**< 数据包的物理层速率编码，仅对非HT(11bg)数据包有效 */
    unsigned : 1;              /**< 保留位 */
    unsigned sig_mode : 2;     /**< 接收数据包的协议：0-非HT(11bg)数据包；1-HT(11n)数据包；3-VHT(11ac)数据包 */
    unsigned : 16;             /**< 保留位 */
    unsigned mcs : 7;          /**< 调制编码方案，如果是HT(11n)数据包，显示调制方式，范围0-76(MSC0~MCS76) */
    unsigned cwb : 1;          /**< 数据包的信道带宽：0-20MHz；1-40MHz */
    unsigned : 16;             /**< 保留位 */
    unsigned smoothing : 1;    /**< 设置为1表示推荐使用信道估计平滑；设置为0表示仅推荐使用每载波独立(非平滑)信道估计 */
    unsigned not_sounding : 1; /**< 设置为0表示PPDU是探测PPDU；设置为1表示PPDU不是探测PPDU。探测PPDU用于请求接收器进行信道估计 */
    unsigned : 1;              /**< 保留位 */
    unsigned aggregation : 1;  /**< 聚合：0-MPDU数据包；1-AMPDU数据包 */
    unsigned stbc : 2;         /**< 空时块码(STBC)：0-非STBC数据包；1-STBC数据包 */
    unsigned fec_coding : 1;   /**< 前向纠错(FEC)，对于使用LDPC的11n数据包设置此标志 */
    unsigned sgi : 1;          /**< 短保护间隔(SGI)：0-长GI；1-短GI */

    unsigned ampdu_cnt : 8;         /**< AMPDU中聚合的子帧数量 */
    unsigned channel : 4;           /**< 接收此数据包的主信道 */
    unsigned secondary_channel : 4; /**< 接收此数据包的辅信道：0-无；1-上方；2-下方 */
    unsigned : 8;                   /**< 保留位 */
    unsigned timestamp : 32;        /**< 时间戳，接收到此数据包的本地时间。只有在未启用调制解调器睡眠或轻睡眠时才精确，单位：微秒 */
    unsigned : 32;                  /**< 保留位 */

    unsigned sig_len : 12; /**< 包括帧校验序列(FCS)的数据包长度 */
    unsigned : 12;         /**< 保留位 */
    unsigned rx_state : 8; /**< 数据包状态：0-无错误；其他-非公开的错误编号 */
} wifi_pkt_rx_ctrl_t;
/**
 * @brief 混杂模式帧类型
 *
 * 传递给混杂模式接收回调函数，用于指示缓冲区中参数的类型。
 *
 */
typedef enum
{
    WIFI_PKT_MGMT, /**< 管理帧，表示 'buf' 参数是 wifi_promiscuous_pkt_t 类型 */
    WIFI_PKT_CTRL, /**< 控制帧，表示 'buf' 参数是 wifi_promiscuous_pkt_t 类型 */
    WIFI_PKT_DATA, /**< 数据帧，表示 'buf' 参数是 wifi_promiscuous_pkt_t 类型 */
    WIFI_PKT_MISC, /**< 其他类型，如MIMO等。'buf' 参数是 wifi_promiscuous_pkt_t 类型，但有效载荷长度为零 */
} wifi_promiscuous_pkt_type_t;

/** @brief 传递给混杂模式接收回调函数 'buf' 参数的有效载荷
 */
typedef struct
{
    wifi_pkt_rx_ctrl_t rx_ctrl; /**< 元数据头部 */
    uint8_t payload[256];         /**< 数据或管理有效载荷。有效载荷的长度由 rx_ctrl.sig_len 描述。内容类型由回调函数的数据包类型参数确定。 */
} wifi_promiscuous_pkt_t;
