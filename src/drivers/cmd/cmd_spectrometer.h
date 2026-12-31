#pragma once

#include <array>
#include <cstdint>
#include <vector>

// USB返回数据的长度
static int32_t RESP_DATA_LENGTH = 16;

namespace SpectrometerCmd
{
/**
 * USB指令文档适用于USB设备，包括USB光谱仪、USB激光器、USB拉曼
 */
//设置积分时间（数据：4个字节，高位在前：MSW-MSB + MSW-LSB + LSW-MSB + LSW-LSB）
static std::vector<uint8_t> cmd_set_integration_time = {0x02};

//主板电源关(光谱仪)
static std::vector<uint8_t> cmd_set_motherboard_power_off = {0x03, 0x00, 0x10};

//主板电源开
static std::vector<uint8_t> cmd_set_motherboard_power_on = {0x03, 0x00, 0x12};

//激光器全开（即：0x0021，0x0031，0x0041同时开，from FPGA）
// static std::vector<uint8_t> cmd_set_laser_all_on = {0x03, 0x00, 0x11};

//激光器全关（即：0x0021，0x0031，0x0041同时关，from FPGA）
// static std::vector<uint8_t> cmd_set_laser_all_off = {0x03, 0x00, 0x00};

//激光器电源开
// static std::vector<uint8_t> cmd_set_laser_power_on = {0x03, 0x00, 0x21};

//激光器电源关
// static std::vector<uint8_t> cmd_set_laser_power_off = {0x03, 0x00, 0x20};

//激光器开（发射激光）
// static std::vector<uint8_t> cmd_set_laser_on = {0x03, 0x00, 0x31};

//激光器关（关闭激光发射）
// static std::vector<uint8_t> cmd_set_laser_off = {0x03, 0x00, 0x30};

//激光器制冷开
// static std::vector<uint8_t> cmd_set_laser_tec_on = {0x03, 0x00, 0x41};

//激光器制冷开
// static std::vector<uint8_t> cmd_set_laser_tec_off = {0x03, 0x00, 0x40};

//光谱仪探测器制冷开
static std::vector<uint8_t> cmd_set_spectrometer_ccd_tec_on = {0x03, 0x00, 0x61};

//光谱仪探测器制冷关
static std::vector<uint8_t> cmd_set_spectrometer_ccd_tec_off = {0x03, 0x00, 0x60};

//设置探测器制冷温度（数据：XXYY, XX是00是正数，01是负数，YY表示温度的绝对值）
static std::vector<uint8_t> cmd_set_spectrometer_ccd_tec_temperature = {0x03, 0x00, 0x62};

/**
查询探测器制冷状态，返回16bytes HEX，格式如下：
第一个字节是TEC当前温度符号位，0代表零上，1代表零下，单位℃
第二个字节是TEC当前温度整数位
第三个字节是TEC当前温度小数位
第四个字节是PID参数P高八位
第五个字节是PID参数P低八位
第六个字节是PID参数I
第七个字节是PID参数D
第八个字节是TEC电流符号位，0代表制冷，1代表制热，单位mA
第九个字节是TEC电流高八位
第十个字节是TEC电流低八位
第十一个字节是制冷是否到位，0表示没有，1表示到位，2表示TEC没开
第十二个字节TEC目标温度符号位，0代表零上，1代表零下，单位℃
第十三个字节TEC目标温度整数位
第十四个字节LD电流高八位（目前输出的是PD电流放大后的电压）
第十五个字节LD电流低八位
第十六个字节上电状态，0表示没上电，1表示上电了
**/
static std::vector<uint8_t> cmd_get_ccd_tec_status = {0x03, 0x00, 0x63};

//扫描电机开（拉曼）
// static std::vector<uint8_t> cmd_set_raman_scan_on = {0x03, 0x00, 0x91};

//扫描电机关
// static std::vector<uint8_t> cmd_set_raman_scan_off = {0x03, 0x00, 0x90};

//设置激光器功率(数据：XXYY，为0x0000~0x0258之间的整数，功率为0~600mW，适用于BLADE固件版本为1.5.3或以前)
// static std::vector<uint8_t> cmd_set_laser_power = {0x04, 0x01};

//设置激光器电流（数据：XXYY为电流值，为0x0000~0x04B0之间的整数，电流为0~1200mA）
// static std::vector<uint8_t> cmd_set_laser_current = {0x04, 0x02};

//设置激光器频率（数据：XXYY，周期长度的一半，为0x000A~0x2710之间的整数，周期长度的一半为10ms~10s，占空比50%，仅用于THBD）
// static std::vector<uint8_t> cmd_set_laser_frequency = {0x04, 0x03};

//设置激光器TEC温度(数据：XXYY，XX是00是正数，01是负数，YY表示温度的绝对值)
// static std::vector<uint8_t> cmd_set_laser_tec_temperature = {0x04, 0x04};

//设置激光器功率,PWM方式(自动矫正)，仅BLADE产品（数据：XXYY，为0x0000~0x12C0之间的整数（0~4800））
// static std::vector<uint8_t> cmd_set_pwm_current = {0x04, 0x05};

//设置激光器功率,PWM方式，仅BLADE产品（数据：XXYY，为0x0000~0x12C0之间的整数（0~4800））
// static std::vector<uint8_t> cmd_set_laser_pwm_power = {0x04, 0x06};

/**------------------读取系数-------------------**/
//获取序列号
static std::vector<uint8_t> cmd_get_serial_number = {0x05, 0x00};

//获取波长校正系数(7阶8个系数)
static std::vector<std::vector<uint8_t>> cmd_get_wavelength_calibration_coefficient = {{0x05, 0x01}, {0x05, 0x02}, {0x05, 0x03}, {0x05, 0x04}};

//获取激发波长
static std::vector<uint8_t> cmd_get_excitation_wavelength = {0x05, 0x05};

//获取非线性校正系数(3阶4个系数)
static std::vector<std::vector<uint8_t>> cmd_get_nonlinear_calibration_coefficient = {{0x05, 0x06}, {0x05, 0x07}, {0x05, 0x08}, {0x05, 0x09},
                                                                                      {0x05, 0x0A}, {0x05, 0x0B}, {0x05, 0x0C}, {0x05, 0x0D}};

//获取非线性矫正阶数
static std::vector<uint8_t> cmd_get_nonlinear_calibration_order = {0x05, 0x0E};

//获取激光功率校正系数(数据：AAAABBBBCCCCDDDD，785&1064：5mw，100mw，300mw和500mw的功率对应的电流值，单位mA；
// 532&405：1mw，20mw，60mw，100mw的功率对应的电流值，单位mA)
static std::vector<uint8_t> cmd_get_laser_power_calibration_coefficient = {0x05, 0x0F};

//获取狭缝(数据：以SLIT开头，后跟狭缝大小，如SLIT25代表25um狭缝)
static std::vector<uint8_t> cmd_get_slit = {0x05, 0x10};

//获取固件版本(数据：主板版本号+固件版本号，如：2.4.0-1.5.1)
static std::vector<uint8_t> cmd_get_firmware_version = {0x05, 0x11};

//获取光谱仪坏点（数据：AAAABBBBCCCCDDDD，最多4个点，不足四位的前面补0，比如第501个坏点就写：0501）
static std::vector<uint8_t> cmd_get_bad_pixel = {0x05, 0x12};

/**
 获取激光器状态，格式如下：
第一个字节是TEC当前温度符号位，0代表零上，1代表零下，单位℃
第二个字节是TEC当前温度整数位
第三个字节是TEC当前温度小数位
第四个字节是PID参数P高八位
第五个字节是PID参数P低八位
第六个字节是PID参数I
第七个字节是PID参数D
第八个字节是TEC电流符号位，0代表制冷，1代表制热，单位mA
第九个字节是TEC电流高八位
第十个字节是TEC电流低八位
第十一个字节是制冷是否到位，0表示没有，1表示到位，2表示TEC没开
第十二个字节TEC目标温度符号位，0代表零上，1代表零下，单位℃
第十三个字节TEC目标温度整数位
第十四个字节LD电流高八位（目前输出的是PD电流放大后的电压）
第十五个字节LD电流低八位
第十六个字节上电状态，0表示没上电，1表示上电了
 */
// static std::vector<uint8_t> cmd_get_laser_status = {0x05, 0x13};

//是否支持主板开关（数据：0xA011表示支持，0xA000表示不支持）
static std::vector<uint8_t> cmd_get_motherboard_control_support = {0x05, 0x14};

//获取Y轴校正系数(5阶6个系数)
static std::vector<std::vector<uint8_t>> cmd_get_y_axis_calibration_coefficient = {{0x05, 0x15}, {0x05, 0x16}, {0x05, 0x17},
                                                                                   {0x05, 0x18}, {0x05, 0x19}, {0x05, 0x1A}};

//获取拉曼位移定标系数(3阶4个系数)
static std::vector<std::vector<uint8_t>> cmd_get_raman_shift_calibration_coefficient = {{0x05, 0x1B}, {0x05, 0x1C}, {0x05, 0x1D}, {0x05, 0x1E}};

//获取拉曼位移偏移量
 static std::vector<uint8_t> cmd_get_raman_shift_gap = {0x05, 0x1F};

//获取ZYNQ固件版本号（数据：PS + PL， 如：PS1.0.0-PL1.0.0）
 static std::vector<uint8_t> cmd_get_firmware_version_zynq = {0x05, 0x21};

//获取网口光谱仪IP（数据：IP地址格式，如：192.168.1.100）
 static std::vector<uint8_t> cmd_get_ip = {0x05, 0x22};

//获取网口光谱仪端口
 static std::vector<uint8_t> cmd_get_port = {0x05, 0x23};

//获取探测器型号
static std::vector<uint8_t> cmd_get_ccd_model = {0x05, 0x24};

//获取探测器频率
static std::vector<uint8_t> cmd_get_ccd_frequency = {0x05, 0x25};

//获取探测器ADC位数（数据：支持14，16，18，20，22位; ）
static std::vector<uint8_t> cmd_get_ccd_adc_bits = {0x05, 0x26};

//获取光谱反转状态(数据：0xA011表示反转，0xA000表示不反转)
static std::vector<uint8_t> cmd_get_spectrum_inversion_status = {0x05, 0x27};

 //获取杂散光点
 static std::vector<uint8_t> cmd_get_spectrum_stray_light_points = {0x05, 0x31};

/**------------------写入系数-------------------**/
//设置序列号
static std::vector<uint8_t> cmd_set_serial_number = {0x06, 0x00};

//设置波长校正系数(7阶8个系数)
static std::vector<std::vector<uint8_t>> cmd_set_wavelength_calibration_coefficient = {{0x06, 0x01}, {0x06, 0x02}, {0x06, 0x03}, {0x06, 0x04}};

//设置激发波长
static std::vector<uint8_t> cmd_set_excitation_wavelength = {0x06, 0x05};

//设置非线性校正系数(3阶4个系数)
static std::vector<std::vector<uint8_t>> cmd_set_nonlinear_calibration_coefficient = {{0x06, 0x06}, {0x06, 0x07}, {0x06, 0x08}, {0x06, 0x09},
                                                                                      {0x06, 0x0A}, {0x06, 0x0B}, {0x06, 0x0C}, {0x06, 0x0D}};

//设置非线性矫正阶数
static std::vector<uint8_t> cmd_set_nonlinear_calibration_order = {0x06, 0x0E};

//设置激光功率校正系数(数据：AAAABBBBCCCCDDDD，785&1064：5mw，100mw，300mw和500mw的功率对应的电流值，单位mA；
// 532&405：1mw，20mw，60mw，100mw的功率对应的电流值，单位mA)
static std::vector<uint8_t> cmd_set_laser_power_calibration_coefficient = {0x06, 0x0F};

//设置狭缝(数据：以SLIT开头，后跟狭缝大小，如SLIT25代表25um狭缝)
static std::vector<uint8_t> cmd_set_slit = {0x06, 0x10};

//设置固件版本(数据：主板版本号+固件版本号，如：2.4.0-1.5.1)
static std::vector<uint8_t> cmd_set_firmware_version = {0x06, 0x11};

//设置光谱仪坏点（数据：AAAABBBBCCCCDDDD，最多4个点，不足四位的前面补0，比如第501个坏点就写：0501）
static std::vector<uint8_t> cmd_set_bad_pixel = {0x06, 0x12};

//设置是否支持主板开关（数据：0xA011表示支持，0xA000表示不支持）
static std::vector<uint8_t> cmd_set_supports_motherboard_control = {0x06, 0x14};

//设置Y轴校正系数(5阶6个系数)
static std::vector<std::vector<uint8_t>> cmd_set_y_axis_calibration_coefficient = {{0x06, 0x15}, {0x06, 0x16}, {0x06, 0x17},
                                                                                   {0x06, 0x18}, {0x06, 0x19}, {0x06, 0x1A}};

//设置拉曼位移定标系数(3阶4个系数)
static std::vector<std::vector<uint8_t>> cmd_set_raman_shift_calibration_coefficient = {{0x06, 0x1B}, {0x06, 0x1C}, {0x06, 0x1D}, {0x06, 0x1E}};

//设置拉曼位移偏移量
 static std::vector<uint8_t> cmd_set_raman_shift_gap = {0x06, 0x1F};

//设置ZYNQ固件版本号（数据：PS + PL， 如：PS1.0.0-PL1.0.0）
static std::vector<uint8_t> cmd_set_firmware_version_zynq = {0x06, 0x21};

//设置网口光谱仪IP（数据：IP地址格式，如：192.168.1.100）
 static std::vector<uint8_t> cmd_set_ip = {0x06, 0x22};

//设置网口光谱仪端口
 static std::vector<uint8_t> cmd_set_port = {0x06, 0x23};

//设置探测器型号
static std::vector<uint8_t> cmd_set_ccd_model = {0x06, 0x24};

//设置探测器频率
static std::vector<uint8_t> cmd_set_ccd_frequency = {0x06, 0x25};

//设置探测器ADC位数（数据：支持14，16，18，20，22位; ）
static std::vector<uint8_t> cmd_set_ccd_adc_bits = {0x06, 0x26};

//设置光谱反转状态(数据：0xA011表示反转，0xA000表示不反转)
static std::vector<uint8_t> cmd_set_spectrum_inversion_status = {0x06, 0x27};

 //设置杂散光点
 static std::vector<uint8_t> cmd_set_spectrum_stray_light_points = {0x06, 0x31};

//写自定义数据，512个byte（光谱仪）
static std::vector<uint8_t> cmd_universal_write = {0x06, 0xE0};

//读自定义数据
static std::vector<uint8_t> cmd_universal_read = {0x05, 0xE0};

//设置LAMP关
static std::vector<uint8_t> cmd_set_lamp_off = {0x07, 0x00};

//设置LAMP开
static std::vector<uint8_t> cmd_set_lamp_on = {0x07, 0x01};

//设置LAMP脉冲延迟时间(数据： AABBCCDD：高位在前，每一个单位代表 1/48M 秒，约20.8333…ns，比如：	AABBCCDD=48：延迟1us)
static std::vector<uint8_t> cmd_set_lamp_delay_time = {0x07, 0x02};

//设置LAMP脉冲宽度(数据： AABBCCDD：高位在前，每一个单位代表 1/48M 秒，约20.8333…ns，比如：	AABBCCDD=48：延迟1us)
static std::vector<uint8_t> cmd_set_lamp_delay_width = {0x07, 0x03};

//设置LAMP脉冲间隔(数据： AABBCCDD：高位在前，每一个单位代表 1/48M 秒，约20.8333…ns，比如：	AABBCCDD=48：延迟1us)
static std::vector<uint8_t> cmd_set_lamp_delay_interval = {0x07, 0x04};

//获取LAMP脉冲延迟时间
static std::vector<uint8_t> cmd_get_lamp_delay_time = {0x07, 0x52};

//获取LAMP脉冲宽度
static std::vector<uint8_t> cmd_get_lamp_delay_width = {0x07, 0x53};

//获取LAMP脉冲间隔
static std::vector<uint8_t> cmd_get_lamp_delay_interval = {0x07, 0x54};

//设置触发延迟关
static std::vector<uint8_t> cmd_set_trigger_delay_off = {0x08, 0x00};

//设置触发延迟开
static std::vector<uint8_t> cmd_set_trigger_delay_on = {0x08, 0x01};

//设置触发延迟时间(数据：AABBCCDD代表4个字节；AABBCCDD是32bit长度的整数，每一个单位代表 1/48M 秒，约20.8333…ns)
static std::vector<uint8_t> cmd_set_trigger_delay_time = {0x08, 0x02};

//获取触发延迟时间
static std::vector<uint8_t> cmd_get_trigger_delay_time = {0x08, 0x52};

//读取光谱，EP2读取
static std::vector<uint8_t> cmd_read_spectrum = {0x09};

/**设置外触发模式，数据格式如下：
 0：Free running
 1：Hardware Level
 2：Synchronous
 3：Hardware Edge
 4：Edge and Free
 5：GODP
 */
static std::vector<uint8_t> cmd_set_trigger_mode = {0x0A, 0x00};

//清空光谱仪缓存
static std::vector<uint8_t> cmd_clear_frame_buffer = {0x0B, 0x01};

//通过网络读取积分时间，返回值的第4至第7字节为大端积分时间计数值
static std::vector<uint8_t> cmd_get_network_integration_time = {0x0C, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00};

//设置光谱仪缓存帧数（数据：2字节，MSB + LSB）
static std::vector<uint8_t> cmd_set_frame_buffer = {0x0B, 0x02};

/**检查光谱仪缓存状态(数据：返回值至少5字节；11620固件可返回7字节，完整格式为10字节：0x0B03 AABBCC DDEE FFGGHH)
 AABBCC代表3个字节；AABBCC是24bit长度的整数：
 AA：是否缓存完成标志位，0x11代表缓存完成，0x00代表尚未完成
 BBCC：MSB+LSB，已缓存帧数，最大65535
 DD：当前状态机的状态
 EE：开始写入数据时置为1，RST之后变为0
 FF：每次收到reset指令后+1，自由溢出（0xff + 0x01 =0x00）
 GGHH：0
 */
static std::vector<uint8_t> cmd_check_frame_buffer_status = {0x0B, 0x03};

/****************************下面是EP0读取******************************************/
//读取主板开启状态（数据：第5位为AA，如：00 00 00 00 AA 00 00 00 00 00 ）
static std::vector<uint8_t> cmd_check_motherboard_status = {0xD1};

//读取FPGA版本号
static std::vector<uint8_t> cmd_get_fpga_version = {0xD2};

//读取积分时间
static std::vector<uint8_t> cmd_get_integration_time = {0xD3};

//查询无缓存光谱仪是否已完成当前积分；EP0响应首字节为0x11时可发送0x09读取光谱。
inline const std::vector<uint8_t> cmd_check_spectrum_status = {0xDD};

//包装发送命令，长度至少16
inline std::vector<uint8_t> cmd_wrapper(std::vector<uint8_t> cmd, int length)
{
    if (static_cast<int32_t>(cmd.size()) < length)
    {
        cmd.resize(length, 0);
    }
    return cmd;
}

} // namespace SpectrometerCmd
