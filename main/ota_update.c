/**
 * ota_update.c - WiFi OTA 固件升级 (ESP-IDF esp_ota_ops + esp_http_server)
 *
 * 方案: 接收端在工作模式下(已连 WiFi)启动一个轻量 HTTP 服务, 端口 8080。
 *       PC/手机浏览器打开 http://<接收端IP>:8080/ , 选择编译产物
 *       build/RECEIVER_HIFI.bin 上传, 设备写入"下一个" OTA app 分区,
 *       校验通过后设置启动分区并自动重启, 新固件生效。
 *
 * 进度: 采用"分块上传"协议 —— 浏览器把固件切成 4KB 块, 逐块 POST /ota_chunk,
 *       服务端每写一块返回 {"received","total","pct"} JSON, 页面据此更新进度条。
 *       (一次 POST 整包无法获得中途写入进度, 故分块; 块间串行, 顺序写入)
 *
 * 分区要求 (partitions.csv, 需 8MB flash):
 *   nvs / otadata / phy_init / ota_0 / ota_1
 *   首次烧录时把当前固件写到 ota_0 (0x20000), bootloader 会根据 otadata 选择。
 *
 * 安全: 只接受 esp_ota_end 校验通过的镜像 (含 magic/校验); 上传中断或校验失败
 *       时 esp_ota_abort, 原运行分区不受影响, 设备继续跑旧固件。
 *       浏览器端失败时调 /ota_abort 复位状态, 可重新选择固件再试。
 */
#include <stdio.h> /* snprintf */
#include <string.h> /* memset/strlen */
#include "esp_log.h" /* ESP_LOGx */
#include "esp_err.h" /* esp_err_t */
#include "esp_http_server.h" /* HTTP 服务器 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_ota_ops.h" /* OTA API (esp_ota_begin/write/end/set_boot_partition) */
#include "esp_system.h" /* esp_restart */
#include "freertos/FreeRTOS.h" /* FreeRTOS */
#include "freertos/task.h" /* vTaskDelay */
#include "esp_heap_caps.h" /* heap_caps_malloc (OTA 缓冲放内部 RAM) */
#include "ota_update.h" /* 本模块接口 */

#define TAG "ota" /* 日志标签 */

#define OTA_HTTP_PORT       8080 /* OTA HTTP 端口 (避开音频 5004 / 发现广播 6000) */
#define OTA_BUF_SZ          4096 /* 分块大小: 每次网络接收+flash 写入 4KB */
#define OTA_REBOOT_DELAY_MS 1500 /* 升级成功后延时重启, 让 HTTP 响应先发完 */

static httpd_handle_t s_server = NULL; /* HTTP 服务句柄 */

/* OTA 会话状态 (块与块之间保持, 全局共享) */
static const esp_partition_t *s_ota_part   = NULL; /* 目标 OTA 分区 */
static esp_ota_handle_t       s_ota_handle = 0;   /* OTA 会话句柄 */
static int                    s_ota_total   = 0;   /* 固件总字节数 */
static int                    s_ota_received = 0;  /* 已写入字节数 */
static bool                   s_ota_active  = false; /* 升级会话进行中 (禁止并发) */

/* 上传页面: 分块上传 + 进度条 */
static const char OTA_HTML[] =
"<!DOCTYPE html><html lang=\"zh-CN\"><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>7CH Receiver OTA</title><style>"
"body{font-family:system-ui,Arial,sans-serif;max-width:620px;margin:40px auto;padding:0 16px;color:#222}"
"h2{color:#0a7}h2 span{font-size:14px;color:#666}"
"input,button{font-size:15px}button{padding:8px 18px;background:#0a7;color:#fff;border:0;border-radius:6px;cursor:pointer}"
"button:disabled{background:#999}"
".wrap{background:#f0f0f0;border-radius:6px;overflow:hidden;margin:12px 0;height:24px}"
".bar{width:0%;height:100%;background:linear-gradient(90deg,#08f,#0a7);transition:width .15s}"
"#pct{font-weight:bold;color:#0a7}"
"pre{background:#f5f5f5;padding:12px;border-radius:6px;white-space:pre-wrap;min-height:60px;font-size:13px}"
".stats{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:10px;margin:12px 0}"
".card{background:#f7f9fa;border:1px solid #e3e8ea;border-radius:8px;padding:10px 12px}"
".card .k{font-size:12px;color:#666}.card .v{font-size:20px;font-weight:600;color:#123;margin-top:4px}"
".card .s{font-size:11px;color:#999;margin-top:3px;line-height:1.4}"
".ok{color:#0a7!important}.bad{color:#c00!important}"
"h3 span{font-size:13px;color:#888;font-weight:normal}"
"h3 button{font-size:12px;padding:5px 12px;font-weight:normal}"
"h3 .btns{float:right;margin-top:-6px}"
"h3 .btns button+button{margin-left:8px}"
"#rbt{background:#c33}"
"</style></head><body>"
"<h2>7CH 接收端固件升级 <span>WiFi OTA · 分块上传</span></h2>"
"<h3>运行状态 <span>每秒自动刷新</span><span class=\"btns\">"
"<button id=\"rst\" onclick=\"resetCnt()\">计数复位</button>"
"<button id=\"rbt\" onclick=\"rebootDev()\">重启</button></span></h3>"
"<div class=\"stats\">"
"<div class=\"card\"><div class=\"k\">时钟同步</div><div class=\"v\" id=\"s_sync\">--</div><div class=\"s\" id=\"s_sync_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">WiFi 信号</div><div class=\"v\" id=\"s_rssi\">--</div><div class=\"s\" id=\"s_rssi_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">收包速率</div><div class=\"v\" id=\"s_pps\">--</div><div class=\"s\" id=\"s_pps_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">累计收包</div><div class=\"v\" id=\"s_total\">--</div><div class=\"s\" id=\"s_total_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">FEC 恢复量</div><div class=\"v\" id=\"s_rec\">--</div><div class=\"s\" id=\"s_rec_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">播放延迟</div><div class=\"v\" id=\"s_late\">--</div><div class=\"s\" id=\"s_late_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">抖动</div><div class=\"v\" id=\"s_jit\">--</div><div class=\"s\" id=\"s_jit_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">补静音</div><div class=\"v\" id=\"s_sil\">--</div><div class=\"s\" id=\"s_sil_s\"></div></div>"
"<div class=\"card\"><div class=\"k\">欠载</div><div class=\"v\" id=\"s_under\">--</div><div class=\"s\" id=\"s_under_s\"></div></div>"
"</div>"
"<p>选择编译产物 <code>build/RECEIVER_HIFI.bin</code> 后点击上传, 设备校验通过会自动重启。</p>"
"<input type=\"file\" id=\"f\" accept=\".bin\"><br><br>"
"<button id=\"b\" onclick=\"up()\">上传并升级</button>"
"<div class=\"wrap\"><div class=\"bar\" id=\"bar\"></div></div>"
"<p>进度: <span id=\"pct\">0%</span> <span id=\"byts\" style=\"color:#888\"></span></p>"
"<pre id=\"log\">等待选择固件...</pre>"
"<script>"
"var CH=4096;"
"function el(id){return document.getElementById(id);}"
"async function up(){"
"var f=el('f').files[0],total=f.size,off=0,ok=true;"
"var bar=el('bar'),pct=el('pct'),byts=el('byts'),log=el('log'),b=el('b');"
"if(!f){log.textContent='请先选择 .bin 固件文件';return;}"
"if(total<100000||total>4000000){log.textContent='文件大小异常: '+total+' 字节 (应为 1M~4M)';return;}"
"b.disabled=true;bar.style.width='0%';pct.textContent='0%';byts.textContent='';"
"log.textContent='开始升级: '+f.name+' ('+total+' 字节, 共 '+Math.ceil(total/CH)+' 块)...';"
"try{"
"while(off<total){"
"var end=Math.min(off+CH,total);"
"var buf=await f.slice(off,end).arrayBuffer();"
"var r=await fetch('/ota_chunk',{method:'POST',headers:{'X-Offset':off,'X-Total':total},body:buf});"
"if(!r.ok){throw new Error(await r.text());}"
"var j=await r.json();"
"off=j.received;"
"var pr=Math.min(100,j.pct);"
"bar.style.width=pr+'%';pct.textContent=Math.round(pr)+'%';"
"byts.textContent=j.received+' / '+j.total+' 字节';"
"if(j.received>=j.total)break;"
"}"
"if(!ok){throw new Error('aborted');}"
"bar.style.width='100%';pct.textContent='100%';"
"var d=await fetch('/ota_done',{method:'POST'});"
"log.textContent+='\\n'+await d.text();"
"log.textContent+='\\n升级成功, 设备将在 1~2 秒后重启。请稍候, 重新打开本页面确认版本。';"
"}catch(e){"
"log.textContent+='\\n[失败] '+e;"
"try{await fetch('/ota_abort',{method:'POST'});}catch(_){}"
"log.textContent+='\\n已复位, 可重新选择固件再试。';"
"b.disabled=false;"
"}"
"}"
"function setv(id,val,cls){var e=el(id);e.textContent=val;if(cls)e.className='v '+cls;}"
"async function pollStat(){"
"try{"
"var r=await fetch('/stat');var j=await r.json();"
"setv('s_sync',j.synced?'已同步':'未同步',j.synced?'ok':'bad');"
"el('s_sync_s').textContent=j.sntp+' · 钟差 '+j.ntp_off+'ms · 对时 '+j.syncs+' 次';"
"if(j.wifi){"
"setv('s_rssi',j.rssi+' dBm');"
"el('s_rssi_s').textContent='信道 '+j.ch;"
"}else{setv('s_rssi','未连接','bad');el('s_rssi_s').textContent='WiFi 未关联 AP';}"
"setv('s_pps',j.pps+' 包/s');"
"el('s_pps_s').textContent=(j.mode==='wall'?'墙钟模式':'本地锚定模式');"
"setv('s_total',j.rx_total);"
"el('s_total_s').textContent='FEC 包 '+j.rx_fec;"
"setv('s_rec',j.recovered);"
"var den=j.rx_total+j.recovered;"
"el('s_rec_s').textContent='恢复率 '+(den?(100*j.recovered/den).toFixed(2):'0.00')+'%';"
"setv('s_late',j.late+' ms');"
"el('s_late_s').textContent='窗口 '+j.late_min+'~'+j.late_max+'ms · 缓冲 '+j.buffer+'ms';"
"setv('s_jit',j.jitter+' ms');"
"el('s_jit_s').textContent='迟到丢弃 '+j.late_drop;"
"setv('s_sil',j.silence+' ms');"
"el('s_sil_s').textContent='累计补静音时长';"
"setv('s_under',j.underrun);"
"el('s_under_s').textContent='累计欠载次数';"
"}catch(e){}"
"}"
"pollStat();setInterval(pollStat,1000);"
"async function resetCnt(){"
"var b=el('rst');if(b.disabled)return;b.disabled=true;"
"try{await fetch('/stat/reset',{method:'POST'});await pollStat();}catch(e){}"
"b.disabled=false;"
"}"
"async function rebootDev(){"
"if(!confirm('确定重启设备?'))return;"
"var b=el('rbt');b.disabled=true;b.textContent='重启中...';"
"try{await fetch('/reboot',{method:'POST'});}catch(e){}"
"el('log').textContent='设备正在重启, 约 2 秒后重新打开本页面。';"
"}"
"</script></body></html>";

/* GET / : 返回上传页面 */
static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8"); /* 声明 HTML 与编码 */
    return httpd_resp_send(req, OTA_HTML, HTTPD_RESP_USE_STRLEN); /* 发送页面 */
}

/* GET /stat : 返回运行状态 JSON (网页每秒轮询) */
static esp_err_t stat_get_handler(httpd_req_t *req)
{
    receiver_stats_t st; /* 运行状态快照 */
    receiver_stats_get(&st); /* receiver.c 填充 */
    char resp[800]; /* JSON 缓冲 */
    snprintf(resp, sizeof(resp),
             "{\"synced\":%d,\"sntp\":\"%s\",\"ntp_off\":%ld,\"syncs\":%lu,"
             "\"pps\":%lu,\"rx_total\":%lu,\"rx_fec\":%lu,\"recovered\":%lu,"
             "\"late\":%ld,\"late_min\":%ld,\"late_max\":%ld,\"jitter\":%ld,"
             "\"buffer\":%lu,\"silence\":%lu,\"underrun\":%lu,\"late_drop\":%lu,"
             "\"trimmed\":%lu,\"dropped\":%lu,\"fec_bad\":%lu,"
             "\"gap_max\":%lu,\"gap_gt15\":%lu,"
             "\"wifi\":%d,\"rssi\":%ld,\"ch\":%lu,\"mode\":\"%s\"}",
             st.synced ? 1 : 0, st.sntp, (long)st.ntp_offset_ms,
             (unsigned long)st.ntp_sync_cnt, (unsigned long)st.rx_pps,
             (unsigned long)st.rx_total, (unsigned long)st.rx_fec,
             (unsigned long)st.recovered, (long)st.late_ms, (long)st.late_min,
             (long)st.late_max, (long)st.jitter_ms, (unsigned long)st.buffer_ms,
             (unsigned long)st.silence_ms, (unsigned long)st.underrun,
             (unsigned long)st.late_drop,
             (unsigned long)st.trimmed, (unsigned long)st.dropped,
             (unsigned long)st.fec_bad, (unsigned long)st.gap_max_ms,
             (unsigned long)st.gap_gt15,
             st.wifi_up ? 1 : 0, (long)st.rssi,
             (unsigned long)st.channel, st.use_wall ? "wall" : "anchor");
    httpd_resp_set_type(req, "application/json; charset=utf-8"); /* JSON 类型 */
    return httpd_resp_sendstr(req, resp); /* 返回 */
}

/* POST /stat/reset : 清零运行状态计数 (网页"计数复位"按钮) */
static esp_err_t stat_reset_handler(httpd_req_t *req)
{
    receiver_stats_reset(); /* receiver.c: 计数与抖动/late 窗口清零, 播放不受影响 */
    ESP_LOGI(TAG, "stats reset by web UI"); /* 日志: 便于现场确认按键生效 */
    httpd_resp_set_type(req, "application/json; charset=utf-8"); /* JSON 类型 */
    return httpd_resp_sendstr(req, "{\"ok\":1}"); /* 返回成功 */
}

/* POST /reboot : 手动重启设备 (网页"重启"按钮) */
static esp_err_t reboot_handler(httpd_req_t *req)
{
    if (s_ota_active) { /* 升级会话进行中: 拒绝, 写 flash 中途重启会留下坏镜像 */
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "OTA in progress, reboot refused"); /* 400 */
        return ESP_FAIL; /* 返回失败 */
    } /* 升级中分支结束 */

    ESP_LOGW(TAG, "reboot requested by web UI"); /* 日志: 便于现场确认按键生效 */
    httpd_resp_set_type(req, "text/plain; charset=utf-8"); /* 纯文本 */
    httpd_resp_sendstr(req, "ok: rebooting..."); /* 先回响应让页面提示 */
    vTaskDelay(pdMS_TO_TICKS(OTA_REBOOT_DELAY_MS)); /* 等响应发完 */
    esp_restart(); /* 重启 */
    return ESP_OK; /* 不会到达 */
}

/* 读取请求头数值 (无则返回 def) */
static int hdr_int(httpd_req_t *req, const char *name, int def)
{
    int len = httpd_req_get_hdr_value_len(req, name); /* 头部长度 */
    if (len <= 0 || len > 16) return def; /* 不存在或过长 */
    char buf[24]; /* 数值缓冲 */
    if (httpd_req_get_hdr_value_str(req, name, buf, sizeof(buf)) != ESP_OK) return def; /* 读取失败 */
    return atoi(buf); /* 转整数 */
}

/* POST /ota_chunk : 写入一块固件数据, 返回进度 JSON
 * 首块 (X-Total 携带且会话未激活) 初始化 OTA 会话; 块间串行保证写入顺序 */
static esp_err_t ota_chunk_handler(httpd_req_t *req)
{
    /* ====== 进入 flash 写入路径前: 提升当前 HTTP 任务到最高业务优先级, 同时让 receiver 的 i2s/net 让路 ====== */
    UBaseType_t prev_pri = uxTaskPriorityGet(NULL); /* 记录原优先级 (默认 HTTP 任务 5) */
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1); /* 提到次最高 (保留最高给系统 IDLE/软中断) */
    extern void receiver_ota_priority(bool pause); /* receiver.c 内: 降/升 i2s/net/disc/stat 优先级 */
    receiver_ota_priority(true); /* 降其他任务到 1, 给 flash 写总线让路 */

    int total_hdr = hdr_int(req, "X-Total", 0); /* 本次上传总字节数 (首块必带) */
    esp_err_t rc = ESP_OK;

    if (!s_ota_active) { /* 会话未开始: 初始化 */
        if (total_hdr <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing X-Total header"); rc = ESP_FAIL; goto cleanup; }
        s_ota_part = esp_ota_get_next_update_partition(NULL);
        if (!s_ota_part) { ESP_LOGE(TAG, "no OTA partition"); httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no OTA partition"); rc = ESP_FAIL; goto cleanup; }
        if ((uint32_t)total_hdr > s_ota_part->size) { ESP_LOGE(TAG, "firmware %d bytes > partition %u", total_hdr, (unsigned)s_ota_part->size); httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "firmware too large"); rc = ESP_FAIL; goto cleanup; }
        esp_err_t err = esp_ota_begin(s_ota_part, OTA_SIZE_UNKNOWN, &s_ota_handle);
        if (err != ESP_OK) { ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err)); httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin failed"); rc = ESP_FAIL; goto cleanup; }
        s_ota_total   = total_hdr;
        s_ota_received = 0;
        s_ota_active  = true;
        ESP_LOGW(TAG, "OTA start: %d bytes -> partition '%s' @0x%08lx", s_ota_total, s_ota_part->label, (unsigned long)s_ota_part->address);
    }

    uint8_t buf[OTA_BUF_SZ];
    int remaining = req->content_len;
    if (remaining > OTA_BUF_SZ) { ESP_LOGE(TAG, "chunk %d > buf %d", remaining, OTA_BUF_SZ); esp_ota_abort(s_ota_handle); s_ota_active = false; httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "chunk too large"); rc = ESP_FAIL; goto cleanup; }

    int got = 0;
    while (got < remaining) {
        int len = httpd_req_recv(req, (char *)buf + got, remaining - got);
        if (len == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (len <= 0) { ESP_LOGE(TAG, "chunk recv failed at %d/%d", s_ota_received, s_ota_total); esp_ota_abort(s_ota_handle); s_ota_active = false; httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "upload interrupted"); rc = ESP_FAIL; goto cleanup; }
        got += len;
    }

    esp_err_t err = esp_ota_write(s_ota_handle, buf, got);
    if (err != ESP_OK) { ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err)); esp_ota_abort(s_ota_handle); s_ota_active = false; httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "flash write failed"); rc = ESP_FAIL; goto cleanup; }

    s_ota_received += got;
    int pct = s_ota_total > 0 ? (int)((int64_t)s_ota_received * 100 / s_ota_total) : 0;
    char resp[96];
    snprintf(resp, sizeof(resp), "{\"received\":%d,\"total\":%d,\"pct\":%d}", s_ota_received, s_ota_total, pct);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_sendstr(req, resp);
    if (s_ota_received % (256 * 1024) < got) { ESP_LOGI(TAG, "OTA progress: %d/%d (%d%%)", s_ota_received, s_ota_total, pct); }

cleanup:
    receiver_ota_priority(false); /* 恢复 receiver 各任务原优先级 */
    vTaskPrioritySet(NULL, prev_pri); /* 恢复 HTTP 任务原优先级 */
    return rc;
}

/* POST /ota_done : 校验镜像、设置启动分区并重启 */
static esp_err_t ota_done_handler(httpd_req_t *req)
{
    if (!s_ota_active) { /* 没有进行中的会话 */
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "no OTA session"); /* 400 */
        return ESP_FAIL; /* 返回失败 */
    } /* 无会话分支结束 */

    esp_err_t err = esp_ota_end(s_ota_handle); /* 结束会话并校验镜像 (magic/校验和) */
    if (err != ESP_OK) { /* 镜像校验失败 */
        ESP_LOGE(TAG, "esp_ota_end failed (invalid image): %s", esp_err_to_name(err)); /* 日志 */
        s_ota_active = false; /* 复位 */
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "image validation failed (wrong file?)"); /* 400 */
        return ESP_FAIL; /* 返回失败 */
    } /* 校验失败分支结束 */

    err = esp_ota_set_boot_partition(s_ota_part); /* 设置下次启动分区 */
    if (err != ESP_OK) { /* 设置失败 */
        ESP_LOGE(TAG, "set_boot_partition failed: %s", esp_err_to_name(err)); /* 日志 */
        s_ota_active = false; /* 复位 */
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "set boot partition failed"); /* 500 */
        return ESP_FAIL; /* 返回失败 */
    } /* 设置失败分支结束 */

    ESP_LOGW(TAG, "OTA success: %d bytes -> '%s', rebooting...", s_ota_received, s_ota_part->label); /* 日志 */
    s_ota_active = false; /* 复位 (重启前清状态) */

    httpd_resp_set_type(req, "text/plain; charset=utf-8"); /* 纯文本 */
    httpd_resp_sendstr(req, "ok: firmware written, device rebooting..."); /* 先回响应让页面显示 */

    vTaskDelay(pdMS_TO_TICKS(OTA_REBOOT_DELAY_MS)); /* 等响应发完 */
    esp_restart(); /* 重启进入新固件 */
    return ESP_OK; /* 不会到达 */
}

/* POST /ota_abort : 放弃本次升级, 复位会话状态 (浏览器端失败时调用, 允许重试) */
static esp_err_t ota_abort_handler(httpd_req_t *req)
{
    if (s_ota_active) { /* 会话进行中才需要放弃 */
        esp_ota_abort(s_ota_handle); /* 放弃写入 */
        s_ota_active = false; /* 复位 */
        ESP_LOGW(TAG, "OTA aborted by client at %d/%d", s_ota_received, s_ota_total); /* 日志 */
    } /* 会话分支结束 */
    httpd_resp_set_type(req, "text/plain; charset=utf-8"); /* 纯文本 */
    httpd_resp_sendstr(req, "ok: aborted, can retry"); /* 返回结果 */
    return ESP_OK; /* 返回成功 */
}

/* 启动 OTA HTTP 服务 */
esp_err_t ota_update_start(void)
{
    if (s_server) return ESP_OK; /* 已启动, 幂等返回 */

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG(); /* 默认配置 */
    cfg.server_port      = OTA_HTTP_PORT; /* 监听 8080 */
    cfg.ctrl_port        = OTA_HTTP_PORT + 1; /* 控制端口错开, 避免冲突 */
    cfg.stack_size       = 8192; /* 服务器任务栈 (分块上传处理用) */
    cfg.max_uri_handlers = 8; /* 8 个路由: /, /stat, /stat/reset, /reboot, /ota_chunk, /ota_done, /ota_abort
                               * 注意必须 >= 实际注册数: 超出会被静默丢弃注册 (返回 404), 早期取 5 时
                               * /ota_done、/ota_abort 注册失败, 导致上传完无法收尾 */
    cfg.lru_purge_enable = true; /* 连接数满时清理最久未用 */
    cfg.recv_wait_timeout = 20; /* 单块接收超时 20s */
    cfg.send_wait_timeout = 20; /* 发送超时 20s */
    /* ESP-IDF v6 httpd_config_t 无 priority 字段, 改用 httpd_req_handle 内部临时提优先级 */

    esp_err_t err = httpd_start(&s_server, &cfg); /* 启动 HTTP 服务 */
    if (err != ESP_OK) { /* 启动失败 */
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err)); /* 日志 */
        s_server = NULL; /* 清空句柄 */
        return err; /* 返回错误 */
    } /* 启动失败分支结束 */

    static const httpd_uri_t uri_root  = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler }; /* 首页 */
    static const httpd_uri_t uri_stat  = { .uri = "/stat", .method = HTTP_GET, .handler = stat_get_handler }; /* 运行状态 */
    static const httpd_uri_t uri_rst   = { .uri = "/stat/reset", .method = HTTP_POST, .handler = stat_reset_handler }; /* 计数复位 */
    static const httpd_uri_t uri_reboot = { .uri = "/reboot", .method = HTTP_POST, .handler = reboot_handler }; /* 手动重启 */
    static const httpd_uri_t uri_chunk = { .uri = "/ota_chunk", .method = HTTP_POST, .handler = ota_chunk_handler }; /* 分块写入 */
    static const httpd_uri_t uri_done  = { .uri = "/ota_done", .method = HTTP_POST, .handler = ota_done_handler }; /* 完成校验 */
    static const httpd_uri_t uri_abort = { .uri = "/ota_abort", .method = HTTP_POST, .handler = ota_abort_handler }; /* 放弃 */
    httpd_register_uri_handler(s_server, &uri_root); /* 注册首页 */
    httpd_register_uri_handler(s_server, &uri_stat); /* 注册运行状态 */
    httpd_register_uri_handler(s_server, &uri_rst);  /* 注册计数复位 */
    httpd_register_uri_handler(s_server, &uri_reboot); /* 注册手动重启 */
    httpd_register_uri_handler(s_server, &uri_chunk); /* 注册分块 */
    httpd_register_uri_handler(s_server, &uri_done); /* 注册完成 */
    httpd_register_uri_handler(s_server, &uri_abort); /* 注册放弃 */

    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL); /* 检查 OTA 分区是否可用 */
    if (next) { /* 分区存在 */
        ESP_LOGI(TAG, "OTA server ready: http://<device-ip>:%d/ (target '%s' @0x%08lx, %u KB)", /* 日志 */
                 OTA_HTTP_PORT, next->label, (unsigned long)next->address, (unsigned)(next->size / 1024)); /* 分区信息 */
    } else { /* 分区缺失: 服务照常启动, 上传时返回错误 */
        ESP_LOGE(TAG, "OTA server started but NO ota partition: check partitions.csv"); /* 警告 */
    } /* 分区检查结束 */
    return ESP_OK; /* 返回成功 */
}
