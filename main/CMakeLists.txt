idf_component_register(SRCS "tcp_log.c" "ota_update.c" "ble_provision.c" "receiver.c" "acm8815.c" "ws2812.c"
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash lwip driver esp_driver_i2s esp_driver_gpio esp_driver_i2c esp_driver_rmt bt cjson esp_http_server app_update
                       INCLUDE_DIRS "")

# 让 lwIP SNTP 按 RFC4330 计算往返时延: 请求携带 T1, 校时用((T2-T1)+(T3-T4))/2 扣除单程传输偏差。
# ESP-IDF v6.1 未提供对应 Kconfig 项, 宏默认在 sntp_opts.h 中为 0, 只能通过编译宏打开;
# 加在 lwip 目标上才能作用于其内部 apps/sntp 源码。
# SNTP_CHECK_RESPONSE=2 额外校验响应时间戳: 服务器未回填 originate 时拒包, 未填 receive 时跳过补偿, 避免脏数据把钟校飞。
idf_component_get_property(_lwip_target lwip COMPONENT_LIB)
if(_lwip_target)
    target_compile_definitions(${_lwip_target} PRIVATE SNTP_CHECK_RESPONSE=2 SNTP_COMP_ROUNDTRIP=1)
endif()

