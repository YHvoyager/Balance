#!/usr/bin/env python3
"""把 app/web/index.html 打包成 ESP-01S 固件能直接用的 web_page.h。

为什么要这一步：ESP-01S 只有 1MB Flash，没有富余空间挂 LittleFS 分区，
所以控制页面用 R"rawliteral(...)" 原始字符串直接编进固件，运行时
ESP8266WebServer 用 send_P() 从 Flash 里直接发出去，不占 RAM。

用法（在仓库根目录）：
    python app/tools/embed_page.py
改了 index.html 之后必须重跑一次，否则手机上看到的是旧页面。
"""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC = ROOT / "app" / "web" / "index.html"
DST = ROOT / "app" / "esp01s-balance" / "src" / "web_page.h"

DELIM = "HTMLPAGE"

def main() -> int:
    if not SRC.exists():
        print(f"找不到 {SRC}", file=sys.stderr)
        return 1

    html = SRC.read_text(encoding="utf-8")

    # 原始字符串的分隔符不能被正文包含，否则编译期直接报错
    if f"){DELIM}\"" in html:
        print(f"正文里出现了 ){DELIM}\" ，换一个分隔符", file=sys.stderr)
        return 1

    out = []
    out.append("/* 自动生成，请勿手改。源文件：app/web/index.html")
    out.append("   重新生成：python app/tools/embed_page.py */")
    out.append("")
    out.append("#ifndef WEB_PAGE_H")
    out.append("#define WEB_PAGE_H")
    out.append("")
    out.append("#include <Arduino.h>")
    out.append("")
    out.append("static const char WEB_PAGE[] PROGMEM = R\"" + DELIM + "(")
    out.append(html)
    out.append(")" + DELIM + "\";")
    out.append("")
    out.append("#endif /* WEB_PAGE_H */")
    out.append("")

    DST.parent.mkdir(parents=True, exist_ok=True)
    DST.write_text("\n".join(out), encoding="utf-8")

    print(f"OK  {SRC.name} -> {DST.name}   {len(html)} 字节")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
