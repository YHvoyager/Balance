/* ===========================================================================
 *  平衡车无线桥  ——  ESP-01S (ESP8266)
 *
 *  手机 ──WiFi──> ESP-01S ──UART0 @115200──> STM32 USART1(PA9/PA10)
 *
 *  三条通路，收到的都是一模一样的文本，最后都灌给 STM32：
 *    ① WebSocket  : ws://192.168.4.1:81     ← 手机页面用它（延迟最低）
 *    ② UDP        : 192.168.4.1:8888       ← 想用别的 App / 网络调试助手时用
 *    ③ HTTP       : http://192.168.4.1     ← 把控制页面发给手机
 *
 *  上行（STM32 → 手机）：串口收到的每一行原样广播给所有 WS 客户端 + 最后一个 UDP 对端。
 *                        STM32 的 VOFA 遥测是 50Hz 文本，手机上用来显示倾角/车速。
 *
 *  ★★ 两个必须知道的前提 ★★
 *
 *  1) 这个固件【不能】在串口上打任何调试信息。
 *     UART0 就是和 STM32 之间的数据线，Serial.print 一句 "hello" 会混进
 *     STM32 的行解析器里。真要看调试输出，用 Serial1（GPIO2 = TXD1），
 *     并打开下面 DEBUG_SERIAL1 宏。
 *
 *  2) ESP-01S 是 AP 模式（自己开热点），不是 STA。
 *     手机连上热点后地址固定是 192.168.4.1，不用查 IP、不用配 DHCP 白名单，
 *     这对"上车就能玩"比让模块去连路由器省事得多。
 * =========================================================================== */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>

#include "web_page.h"

/* ------------------------------ 配置 ------------------------------------- */

#define AP_SSID        "BalanceCar"
#define AP_PASSWORD    "12345678"     /* 至少 8 位，否则 softAP 起不来 */
#define HTTP_PORT      80
#define WS_PORT        81
#define UDP_PORT       8888

/* 调试口：ESP-01S 的 GPIO2 是 TXD1，默认悬空。要用就接 USB-TTL 的 RX。 */
// #define DEBUG_SERIAL1

#define CMD_MIN_GAP_MS 8              /* 下行命令最小间隔，防对端刷爆串口 */

/* ------------------------------ 对象 ------------------------------------- */

ESP8266WebServer  server(HTTP_PORT);
WebSocketsServer  ws(WS_PORT);
WiFiUDP           udp;

static char     s_line[192];          /* 串口上行的分行缓冲 */
static uint16_t s_len = 0;

static uint32_t s_lastCmdMs = 0;

static IPAddress s_udpPeerIp;
static uint16_t  s_udpPeerPort = 0;
static bool      s_udpPeerValid = false;

/* ------------------------------ 工具 ------------------------------------- */

/* 把一条命令写给 STM32：统一补一个 '\n'（STM32 侧 Vofa 是按行分帧的）。
   ★ 必须保证"一条命令一行"：如果对端发来不带换行的 "(10,20)"，
     这里是唯一补换行的地方；漏了它 STM32 永远收不到完整的一行。 */
static void sendToStm32(const uint8_t *data, size_t len)
{
    if (len == 0) return;

    uint32_t now = millis();
    if (now - s_lastCmdMs < CMD_MIN_GAP_MS) return;   /* 限速，别把串口灌满 */
    s_lastCmdMs = now;

    /* 去掉尾部可能已有的 \r \n，再统一补一个 \n，避免出现空行 */
    while (len > 0 && (data[len - 1] == '\r' || data[len - 1] == '\n')) len--;
    if (len == 0) return;

    Serial.write(data, len);
    Serial.write('\n');

#ifdef DEBUG_SERIAL1
    Serial1.printf("[TX] %.*s\n", (int)len, (const char *)data);
#endif
}

/* 上行一行 → 广播给所有手机 */
static void broadcastLine(const char *line)
{
    if (ws.connectedClients() > 0) {
        ws.broadcastTXT((const uint8_t *)line, strlen(line));
    }
    if (s_udpPeerValid) {
        udp.beginPacket(s_udpPeerIp, s_udpPeerPort);
        udp.write((const uint8_t *)line, strlen(line));
        udp.endPacket();
    }
}

/* ------------------------- WebSocket 回调 -------------------------------- */

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length)
{
    switch (type) {
    case WStype_DISCONNECTED:
        /* ★ 手机断开（切后台、锁屏、走出范围）时立刻发一次 (0,0)。
           这不是多此一举：STM32 侧本来就有 400ms 失联保护，
           这里只是让"主动断开"这种情况停得更干脆（不用等 400ms）。 */
        sendToStm32((const uint8_t *)"(0,0)", 5);
#ifdef DEBUG_SERIAL1
        Serial1.printf("[WS] #%u 断开\n", num);
#endif
        break;

    case WStype_CONNECTED:
#ifdef DEBUG_SERIAL1
        Serial1.printf("[WS] #%u 连接 %s\n", num, payload);
#endif
        break;

    case WStype_TEXT:
        sendToStm32(payload, length);
        break;

    default:
        break;
    }
}

/* ------------------------------ UDP -------------------------------------- */

static void pollUdp()
{
    int size = udp.parsePacket();
    if (size <= 0) return;

    uint8_t buf[64];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n <= 0) return;

    s_udpPeerIp   = udp.remoteIP();       /* 记住对端，遥测要按原路回去 */
    s_udpPeerPort = udp.remotePort();
    s_udpPeerValid = true;

    sendToStm32(buf, (size_t)n);
}

/* ------------------------------ 串口 ------------------------------------- */

static void pollSerial()
{
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c < 0) break;

        if (c == '\n') {
            if (s_len > 0) {
                s_line[s_len] = '\0';
                broadcastLine(s_line);
                s_len = 0;
            }
        } else if (c != '\r') {
            if (s_len < sizeof(s_line) - 1) {
                s_line[s_len++] = (char)c;
            } else {
                s_len = 0;          /* 超长直接丢，宁可少发一行也不能越界 */
            }
        }
    }
}

/* ------------------------------ setup ------------------------------------ */

void setup()
{
#ifdef DEBUG_SERIAL1
    Serial1.begin(115200);
    Serial1.println("\n[BOOT] balance bridge");
#endif

    /* UART0 是数据线：115200 8N1，和 STM32 的 USART1 一致。
       RX 缓冲加大到 512：STM32 的遥测是 50Hz 一次近 90 字节，
       默认 256 字节缓冲在 WiFi 忙的时候容易溢出丢行。 */
    Serial.setRxBufferSize(512);
    Serial.begin(115200, SERIAL_8N1, SERIAL_FULL);
    Serial.setDebugOutput(false);        /* ★ 关掉 SDK 往串口打日志 */

    /* AP 模式 */
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);  /* 睡眠会让指令延迟抖到几十 ms */
    WiFi.softAP(AP_SSID, AP_PASSWORD);

    /* Web 控制页 + WebSocket + UDP */
    server.on("/", []() {
        server.sendHeader("Cache-Control", "max-age=600");
        server.send_P(200, "text/html; charset=utf-8", WEB_PAGE);
    });
    server.on("/favicon.ico", []() { server.send(204, "text/plain", ""); });
    server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
    server.begin();

    ws.begin();
    ws.onEvent(onWsEvent);

    udp.begin(UDP_PORT);

    /* ★ 开机先给 STM32 发一条 (0,0)：万一它是带着上次的摇杆值复位/上电的，
       这一条会立刻把它拉回停车状态。 */
    delay(50);
    Serial.write("(0,0)\n");
}

/* ------------------------------ loop ------------------------------------- */

void loop()
{
    server.handleClient();
    ws.loop();
    pollUdp();
    pollSerial();
}
