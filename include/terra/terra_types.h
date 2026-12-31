#pragma once
#include "terra_status.h"
#include <cstdint>

#ifdef __cplusplus
extern "C"
{
#endif

    // ============================================================
    //  句柄
    // ============================================================
    typedef int32_t terra_handle_t;
#define TERRA_INVALID_HANDLE ((terra_handle_t)(-1))

    // ============================================================
    //  设备类型
    // ============================================================
    typedef enum
    {
        TERRA_DEV_UNKNOWN = 0x00,
        TERRA_DEV_SPECTROMETER_USB = 0x01,
        TERRA_DEV_SPECTROMETER_NET = 0x02,
        TERRA_DEV_LASER_USB = 0x11,
        TERRA_DEV_LASER_SERIAL = 0x12,
        TERRA_DEV_RAMAN_USB = 0x21,     //手持拉曼
        TERRA_DEV_RAMAN_MODULE = 0x22,  //拉曼模块（不带显示屏）
        TERRA_DEV_RAMAN_ONLINE = 0x23,  // 虚拟组合拉曼（两个设备：激光器 + 光谱仪）
    } terra_device_type_t;

    // ============================================================
    //  能力位标志
    // ============================================================
    typedef uint32_t terra_capability_t;

#define TERRA_CAP_NONE (0u)
#define TERRA_CAP_BOARD_POWER (1u << 0)  // 主板电源控制
#define TERRA_CAP_CCD_TEC (1u << 1)      // 探测器温控
#define TERRA_CAP_TRIGGER (1u << 2)      // 外触发
#define TERRA_CAP_FRAME_BUFFER (1u << 3) // 帧缓冲
#define TERRA_CAP_LAMP (1u << 5)         // Lamp

    // ============================================================
    //  触发模式
    // ============================================================
    typedef enum
    {
        TERRA_TRIGGER_FREE = 0,
        TERRA_TRIGGER_HW_LEVEL = 1,
        TERRA_TRIGGER_SYNC = 2,
        TERRA_TRIGGER_HW_EDGE = 3,
        TERRA_TRIGGER_EDGE_FREE = 4,
    } terra_trigger_mode_t;

    // ============================================================
    //  设备基本信息
    // ============================================================
    typedef struct
    {
        terra_device_type_t type;
        char serial_number[64];
        char model[64];
        char firmware_version[32];
        char fpga_version[32];
        int32_t pixel_count;
        int32_t adc_bits;
        double min_integration_time_ms;
        double max_integration_time_ms;
    } terra_device_info_t;

    // ============================================================
    //  采谱参数
    // ============================================================
    typedef struct
    {
        double integration_time_ms; // 积分时间 (ms)
        int32_t average_count;      // 平均次数（≥1）
        int32_t trigger_mode;       // terra_trigger_mode_t
        int32_t frame_buffer_count; // 帧缓冲帧数（0=不启用）
        double trigger_delay_ms;    // 触发延时 (ms)
        int32_t boxcar_width;       // Boxcar 平滑宽度（0=禁用）
        int32_t timeout_ms;         // 采谱超时（0=默认）
    } terra_acq_param_t;

    // ============================================================
    //  光谱帧信息
    // ============================================================
    typedef struct
    {
        double integration_time_ms; // 当前帧尾中记录的实际积分时间，单位 ms。
        uint32_t frame_index;       // 当前帧尾中记录的设备有效帧计数值。
    } terra_spectrum_frame_info_t;

    // ============================================================
    //  激光器状态
    // ============================================================
    typedef struct
    {
        uint8_t tec_temperature_sign;       // 第1字节：0=零上，1=零下。
        uint8_t tec_temperature_integer;    // 第2字节：当前温度整数部分。
        uint8_t tec_temperature_decimal;    // 第3字节：当前温度小数部分。
        uint16_t tec_pid_p;                 // 第4~5字节：PID 参数 P，大端序。
        uint8_t tec_pid_i;                  // 第6字节：PID 参数 I。
        uint8_t tec_pid_d;                  // 第7字节：PID 参数 D。
        uint8_t tec_current_direction;      // 第8字节：0=制冷，1=制热。
        uint16_t tec_current_ma;            // 第9~10字节：TEC 电流绝对值，单位 mA，大端序。
        uint8_t tec_ready_state;            // 第11字节：0=未到位，1=已到位，2=TEC 未开启。
        uint8_t tec_target_temperature_sign; // 第12字节：0=零上，1=零下。
        uint8_t tec_target_temperature_integer; // 第13字节：目标温度整数部分。
        uint16_t pd_amplified_voltage_raw;  // 第14~15字节：PD 放大电压原始值，大端序。
        uint8_t drive_power_on;             // 第16字节：0=驱动电源关闭，1=驱动电源开启。
    } terra_laser_status_t;

    // ============================================================
    //  网口连接参数
    // ============================================================
    typedef struct
    {
        char remote_ip[64];
        int32_t remote_port;
        char local_ip[64];
    } terra_net_param_t;

    /** 网口光谱仪系列。 */
    typedef enum terra_net_device_family_e
    {
        TERRA_NET_DEVICE_FAMILY_QCAM = 1,
        TERRA_NET_DEVICE_FAMILY_QCAT = 2,
    } terra_net_device_family_t;

    /** SDK 本地心跳状态，读取时无需等待设备网络响应。 */
    typedef struct
    {
        int32_t running;           // 定时心跳是否运行。
        terra_status_t last_error; // 心跳停止原因，正常时为 TERRA_OK。
    } terra_heartbeat_status_t;

    /** 网口光谱仪发现结果。字符串字段均以零结尾。 */
    typedef struct
    {
        terra_net_device_family_t device_family; // 由设备序列号识别的系列。
        char serial_number[17]; // 设备序列号，最多 16 字节。
        char remote_ip[16];     // 设备 IPv4 地址。
        char local_ip[16];      // 收到应答的本机 IPv4 地址。
    } terra_net_discovery_info_t;

    /** 发现时选择的通信方式，可按位组合。 */
    typedef enum
    {
        TERRA_DISCOVERY_USB = 1,
        TERRA_DISCOVERY_SERIAL = 2,
        TERRA_DISCOVERY_NET = 4,
        TERRA_DISCOVERY_ALL = 7
    } terra_discovery_transport_t;

    /** 统一发现选项，使用零初始化后填写 struct_size。 */
    typedef struct
    {
        uint32_t struct_size; // 当前结构体大小。
        uint32_t transports; // 通信方式组合，零表示全部。
        int32_t timeout_ms; // 网口扫描窗口，零表示1000毫秒。
        int32_t serial_timeout_ms; // 每个串口查询超时，零表示300毫秒。
        char local_ip[64]; // 网口扫描网卡，空表示所有网卡。
    } terra_discovery_options_t;

    /** 统一设备发现结果，扫描结束后不持有设备连接。 */
    typedef struct
    {
        uint32_t transport; // 单个通信方式标志。
        terra_device_type_t type; // 设备类型。
        char serial_number[64]; // 业务序列号。
        char model[64]; // 已识别型号，网口只提供系列名。
        char address[128]; // COM端口、POSIX路径或远端IP。
        char local_ip[64]; // 网口接收广播的本机IP。
        int32_t port; // 网口默认连接端口5001，设备实际配置可能不同。
        int32_t baud_rate; // 串口波特率115200。
        int32_t usb_bus; // USB总线号。
        int32_t usb_address; // USB地址，仅本次插入有效。
    } terra_discovery_device_info_t;

    // ============================================================
    //  串口激光器连接参数
    // ============================================================
    typedef struct
    {
        char port_name[64];       // COM端口，例如 COM9。
        int32_t baud_rate;        // 波特率；0表示使用设备默认115200。
        int32_t read_timeout_ms;  // 单次读取超时；0表示默认1000ms。
        int32_t write_timeout_ms; // 单次写入超时；0表示默认1000ms。
    } terra_serial_laser_param_t;

    // ============================================================
    //  连续采谱回调
    // ============================================================
    /** 光谱软件处理步骤位标志，同时用于失败阶段。 */
    typedef enum terra_spectrum_processing_flag_e
    {
        TERRA_PROCESS_NONE = 0,
        TERRA_PROCESS_BACKGROUND = 1,
        TERRA_PROCESS_NONLINEAR = 2,
        TERRA_PROCESS_DARK_CURRENT = 4,
        TERRA_PROCESS_STRAY_LIGHT = 8
    } terra_spectrum_processing_flag_t;

    /** 每帧处理结果；采集成功但算法失败时返回最后成功阶段的数据。 */
    typedef struct
    {
        uint32_t requested_flags; // 请求执行的处理。
        uint32_t applied_flags; // 已成功提交的处理。
        int32_t failed_stage; // 失败阶段，使用处理位标志，0 表示无失败。
        int32_t processing_status; // 处理错误码，0 表示成功。
    } terra_spectrum_processing_info_t;

    typedef void (*terra_spectrum_cb_t)(terra_handle_t handle, const double *data, int32_t length, const terra_spectrum_processing_info_t *processing_info, void *user_data);

    /** 连续采集状态快照；统计针对最近一次成功启动的采集。 */
    typedef struct
    {
        int32_t running;                    // 1 表示正在采集，0 表示已停止。
        terra_status_t last_error;          // 本轮采集最近一次终止错误；正常时为 TERRA_OK。
        uint64_t dropped_frames;            // 回调队列满时丢弃的帧数，不包含停止时丢弃的帧。
    } terra_spectrum_stream_status_t;

#ifdef __cplusplus
}
#endif
