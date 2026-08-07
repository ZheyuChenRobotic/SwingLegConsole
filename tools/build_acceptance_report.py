from __future__ import annotations

import hashlib
import shutil
from datetime import datetime
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_LINE_SPACING
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
DELIVERY_ROOT = ROOT.parent
EXE_PATH = DELIVERY_ROOT / "CD1_SwingLegConsole_20260807.exe"
OUTPUT_PATH = DELIVERY_ROOT / "CD1温度与角度稳定采集接入及验收报告_2026-08-07.docx"
REPO_COPY = ROOT / "docs" / OUTPUT_PATH.name

BLUE = "2E74B5"
DARK_BLUE = "1F4D78"
INK = "0B2545"
MUTED = "5B6573"
LIGHT_GRAY = "F2F4F7"
CALLOUT = "F4F6F9"
GREEN = "1F6B3A"
AMBER = "7A5A00"
RED = "9B1C1C"
WHITE = "FFFFFF"


def set_run_font(
    run,
    *,
    name: str = "Calibri",
    east_asia: str = "Microsoft YaHei",
    size: float | None = None,
    color: str | None = None,
    bold: bool | None = None,
    italic: bool | None = None,
) -> None:
    run.font.name = name
    rpr = run._element.get_or_add_rPr()
    fonts = rpr.rFonts
    if fonts is None:
        fonts = OxmlElement("w:rFonts")
        rpr.insert(0, fonts)
    fonts.set(qn("w:ascii"), name)
    fonts.set(qn("w:hAnsi"), name)
    fonts.set(qn("w:eastAsia"), east_asia)
    if size is not None:
        run.font.size = Pt(size)
    if color is not None:
        run.font.color.rgb = RGBColor.from_string(color)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic


def set_cell_shading(cell, fill: str) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    shading = tc_pr.find(qn("w:shd"))
    if shading is None:
        shading = OxmlElement("w:shd")
        tc_pr.append(shading)
    shading.set(qn("w:fill"), fill)


def set_cell_margins(cell, top=80, start=120, bottom=80, end=120) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    tc_mar = tc_pr.find(qn("w:tcMar"))
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for side, value in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        tag = tc_mar.find(qn(f"w:{side}"))
        if tag is None:
            tag = OxmlElement(f"w:{side}")
            tc_mar.append(tag)
        tag.set(qn("w:w"), str(value))
        tag.set(qn("w:type"), "dxa")


def set_table_geometry(table, widths: list[int], *, indent=120) -> None:
    if sum(widths) != 9360:
        raise ValueError(f"table widths must total 9360 DXA: {widths}")
    table.alignment = WD_TABLE_ALIGNMENT.LEFT
    table.autofit = False
    tbl_pr = table._tbl.tblPr
    tbl_w = tbl_pr.find(qn("w:tblW"))
    if tbl_w is None:
        tbl_w = OxmlElement("w:tblW")
        tbl_pr.append(tbl_w)
    tbl_w.set(qn("w:w"), "9360")
    tbl_w.set(qn("w:type"), "dxa")
    tbl_ind = tbl_pr.find(qn("w:tblInd"))
    if tbl_ind is None:
        tbl_ind = OxmlElement("w:tblInd")
        tbl_pr.append(tbl_ind)
    tbl_ind.set(qn("w:w"), str(indent))
    tbl_ind.set(qn("w:type"), "dxa")
    layout = tbl_pr.find(qn("w:tblLayout"))
    if layout is None:
        layout = OxmlElement("w:tblLayout")
        tbl_pr.append(layout)
    layout.set(qn("w:type"), "fixed")

    grid = table._tbl.tblGrid
    for child in list(grid):
        grid.remove(child)
    for width in widths:
        col = OxmlElement("w:gridCol")
        col.set(qn("w:w"), str(width))
        grid.append(col)

    for row in table.rows:
        cant_split = OxmlElement("w:cantSplit")
        row._tr.get_or_add_trPr().append(cant_split)
        for cell, width in zip(row.cells, widths):
            cell.width = Inches(width / 1440)
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            tc_w = cell._tc.get_or_add_tcPr().find(qn("w:tcW"))
            if tc_w is None:
                tc_w = OxmlElement("w:tcW")
                cell._tc.get_or_add_tcPr().append(tc_w)
            tc_w.set(qn("w:w"), str(width))
            tc_w.set(qn("w:type"), "dxa")
            set_cell_margins(cell)


def repeat_header(row) -> None:
    tr_pr = row._tr.get_or_add_trPr()
    header = OxmlElement("w:tblHeader")
    header.set(qn("w:val"), "true")
    tr_pr.append(header)


def style_cell_text(cell, *, bold=False, color=INK, align=WD_ALIGN_PARAGRAPH.LEFT) -> None:
    for paragraph in cell.paragraphs:
        paragraph.alignment = align
        paragraph.paragraph_format.space_before = Pt(0)
        paragraph.paragraph_format.space_after = Pt(0)
        paragraph.paragraph_format.line_spacing = 1.05
        for run in paragraph.runs:
            set_run_font(run, size=9.5, color=color, bold=bold)


def add_table(doc, headers: list[str], rows: list[list[str]], widths: list[int]):
    table = doc.add_table(rows=1, cols=len(headers))
    table.style = "Table Grid"
    set_table_geometry(table, widths)
    repeat_header(table.rows[0])
    for cell, value in zip(table.rows[0].cells, headers):
        cell.text = value
        set_cell_shading(cell, LIGHT_GRAY)
        style_cell_text(cell, bold=True, color=INK, align=WD_ALIGN_PARAGRAPH.CENTER)
    for values in rows:
        cells = table.add_row().cells
        for cell, value in zip(cells, values):
            cell.text = value
            style_cell_text(cell)
    set_table_geometry(table, widths)
    after = doc.add_paragraph()
    after.paragraph_format.space_before = Pt(4)
    after.paragraph_format.space_after = Pt(4)
    return table


def add_body(doc, text: str, *, bold_lead: str = ""):
    paragraph = doc.add_paragraph()
    if bold_lead and text.startswith(bold_lead):
        lead = paragraph.add_run(bold_lead)
        set_run_font(lead, size=11, color=INK, bold=True)
        rest = paragraph.add_run(text[len(bold_lead):])
        set_run_font(rest, size=11, color=INK)
    else:
        run = paragraph.add_run(text)
        set_run_font(run, size=11, color=INK)
    return paragraph


def add_numbered(doc, text: str) -> None:
    paragraph = doc.add_paragraph(style="List Number")
    run = paragraph.add_run(text)
    set_run_font(run, size=11, color=INK)


def add_callout(doc, label: str, text: str, *, color=GREEN) -> None:
    table = doc.add_table(rows=1, cols=1)
    table.style = "Table Grid"
    set_table_geometry(table, [9360])
    repeat_header(table.rows[0])
    cell = table.cell(0, 0)
    set_cell_shading(cell, CALLOUT)
    paragraph = cell.paragraphs[0]
    paragraph.paragraph_format.space_before = Pt(2)
    paragraph.paragraph_format.space_after = Pt(2)
    lead = paragraph.add_run(label + "  ")
    set_run_font(lead, size=11, color=color, bold=True)
    body = paragraph.add_run(text)
    set_run_font(body, size=11, color=INK)
    doc.add_paragraph().paragraph_format.space_after = Pt(2)


def add_page_number(paragraph) -> None:
    paragraph.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    run = paragraph.add_run("第 ")
    set_run_font(run, size=9, color=MUTED)
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instruction = OxmlElement("w:instrText")
    instruction.set(qn("xml:space"), "preserve")
    instruction.text = " PAGE "
    separate = OxmlElement("w:fldChar")
    separate.set(qn("w:fldCharType"), "separate")
    display = OxmlElement("w:t")
    display.text = "1"
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    run._r.extend((begin, instruction, separate, display, end))
    tail = paragraph.add_run(" 页")
    set_run_font(tail, size=9, color=MUTED)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest().upper()


def build() -> None:
    if not EXE_PATH.is_file():
        raise FileNotFoundError(EXE_PATH)
    exe_hash = sha256(EXE_PATH)
    exe_size = EXE_PATH.stat().st_size

    doc = Document()
    section = doc.sections[0]
    section.page_width = Inches(8.5)
    section.page_height = Inches(11)
    section.top_margin = Inches(1)
    section.right_margin = Inches(1)
    section.bottom_margin = Inches(1)
    section.left_margin = Inches(1)
    section.header_distance = Inches(0.492)
    section.footer_distance = Inches(0.492)

    normal = doc.styles["Normal"]
    normal.font.name = "Calibri"
    normal.font.size = Pt(11)
    normal._element.rPr.rFonts.set(qn("w:ascii"), "Calibri")
    normal._element.rPr.rFonts.set(qn("w:hAnsi"), "Calibri")
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
    normal.paragraph_format.space_before = Pt(0)
    normal.paragraph_format.space_after = Pt(6)
    normal.paragraph_format.line_spacing = 1.10

    for name, size, color, before, after in (
        ("Heading 1", 16, BLUE, 16, 8),
        ("Heading 2", 13, BLUE, 12, 6),
        ("Heading 3", 12, DARK_BLUE, 8, 4),
    ):
        style = doc.styles[name]
        style.font.name = "Calibri"
        style.font.size = Pt(size)
        style.font.bold = True
        style.font.color.rgb = RGBColor.from_string(color)
        style._element.rPr.rFonts.set(qn("w:ascii"), "Calibri")
        style._element.rPr.rFonts.set(qn("w:hAnsi"), "Calibri")
        style._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
        style.paragraph_format.space_before = Pt(before)
        style.paragraph_format.space_after = Pt(after)
        style.paragraph_format.keep_with_next = True

    for name in ("List Number", "List Bullet"):
        style = doc.styles[name]
        style.font.name = "Calibri"
        style.font.size = Pt(11)
        style._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
        style.paragraph_format.left_indent = Inches(0.5)
        style.paragraph_format.first_line_indent = Inches(-0.25)
        style.paragraph_format.space_after = Pt(8)
        style.paragraph_format.line_spacing = 1.167

    header = section.header
    hp = header.paragraphs[0]
    hp.alignment = WD_ALIGN_PARAGRAPH.LEFT
    left = hp.add_run("CD1 温度与角度稳定采集")
    set_run_font(left, size=9, color=MUTED, bold=True)
    right = hp.add_run("  |  验收报告 · 2026-08-07")
    set_run_font(right, size=9, color=MUTED)
    add_page_number(section.footer.paragraphs[0])

    # memo_masthead named opening override.
    title = doc.add_paragraph()
    title.paragraph_format.space_before = Pt(16)
    title.paragraph_format.space_after = Pt(4)
    run = title.add_run("CD1 温度与角度稳定采集\n接入及验收报告")
    set_run_font(run, size=23, color="000000", bold=True)
    subtitle = doc.add_paragraph()
    subtitle.paragraph_format.space_after = Pt(16)
    run = subtitle.add_run("实时采集、会话日志、历史曲线与独立 EXE 交付")
    set_run_font(run, size=14, color="373737")
    for label, value in (
        ("对象", "CD1 摆腿关节测试控制台（Runtime7）"),
        ("验收日期", "2026-08-07（Asia/Shanghai）"),
        ("交付目录", str(DELIVERY_ROOT)),
        ("交付状态", "可导出；实机采集证据已完成，最终包本机独立启动通过"),
    ):
        p = doc.add_paragraph()
        p.paragraph_format.space_after = Pt(2)
        lr = p.add_run(label + "：")
        set_run_font(lr, size=11, color="000000", bold=True)
        vr = p.add_run(value)
        set_run_font(vr, size=11, color="000000")

    doc.add_heading("1. 验收结论", level=1)
    add_callout(
        doc,
        "结论：通过",
        "主程序已实现联通后自动启动的 16 关节温度与角度检测，按 5 Hz 刷新，"
        "按 5 秒写入一次完整 16 路记录；历史窗口可查看原始文本与 32 条温度曲线。",
    )
    add_body(
        doc,
        "最终版本保留原运动参数和真实 Ctrl+C（0x03）停止语义，未为本次温度功能修改运动参数、"
        "控制增益或停止方式。最终单文件 EXE 已内嵌完整 7 目录、ECAN 安装包与温度兼容载荷。",
    )
    add_table(
        doc,
        ["验收项", "结果", "证据摘要"],
        [
            ["实时温度/角度", "通过", "16/16 完整反馈；主界面 5 Hz；0°/状态0按原值保留"],
            ["自动日志", "通过", "每连接一文件；每5秒一批16行；断联写结束时间与原因"],
            ["历史查看", "通过", "全屏日志列表、原始文本、32条二维温度曲线、阅读手册"],
            ["路径与迁移", "通过", "D盘→EXE目录自动兜底；手选目录时校验迁移旧日志"],
            ["独立 EXE", "通过", "异地目录/临时工作目录离线启动退出码0；资源内嵌已核对"],
        ],
        [2300, 1200, 5860],
    )

    doc.add_page_break()
    doc.add_heading("2. 原程序间歇性检测不到温度的原因", level=1)
    add_body(
        doc,
        "问题不是关节损坏导致，也不是温度与运动逻辑必然冲突，而是采集链路对设备当前反馈形态和网络到达节奏的假设过窄。主要原因如下。",
    )
    add_numbered(
        doc,
        "旧实现按电脑收到数据包的到达时间限流。SSH/tcpdump 会把机器人端连续包成批送达，"
        "即使源端正常产生反馈，电脑端也可能出现短突发和长间隔；到达时间限流会误丢有效帧，"
        "曾观察到约 3.48–3.99 Hz，并触发界面等待或陈旧判断。",
    )
    add_numbered(
        doc,
        "旧链路主要等待标准 DDS/RTPS 反馈。当 swing_leg_run 等厂家进程占用并消费反馈时，"
        "标准主题可能没有完整 16 路帧，但关节底层数据仍存在，因此会出现“连接正常但温度空白”。",
    )
    add_numbered(
        doc,
        "联通时 motion_master.service / robot_server.service 的实际状态不固定。旧程序没有在温度启动前"
        "统一检查与恢复反馈服务，导致相同电脑和机器人在不同时间得到不同结果。",
    )
    add_numbered(
        doc,
        "高频 Qt 信号线程在当前 PyQt5/Python 组合下曾发生原生异常，造成工作线程停止而界面仍存在。"
        "现改为 Python Thread + 有界队列，由主线程定时取最新完整帧，消除高频跨线程信号压力。",
    )
    add_numbered(
        doc,
        "早期 EXE 依赖开发机固定资源路径，移动后可能提示本地上传包缺失。最终包改为内嵌资源并通过"
        "运行时解包路径定位，不再依赖桌面目录结构。",
    )
    add_callout(
        doc,
        "关键修正",
        "5 Hz 限流改用机器人源时间戳，而不是 SSH 包到达时间；无源时间戳的兼容文本路径才使用"
        "到达时间兜底。这样网络突发不会再把本应保留的反馈误判为重复。",
        color=BLUE,
    )

    doc.add_heading("3. 兼容采集与数据完整性设计", level=1)
    add_table(
        doc,
        ["路径", "适用状态", "处理方式", "切换规则"],
        [
            ["标准 DDS/RTPS", "系统反馈服务正常", "只读抓取完整反馈，按源时间戳稳定至5 Hz", "优先路径；陈旧后自动恢复"],
            ["进程内存反馈", "厂家运动进程持有反馈", "只读提取现存进程的16路状态，不写控制命令", "标准路径无帧时自动接管"],
            ["兼容文本/ROS CSV", "旧节点或调试输出", "严格解析16个唯一关节后才形成一帧", "仅作兼容兜底"],
        ],
        [1800, 2200, 3460, 1900],
    )
    add_body(
        doc,
        "完整性规则：一帧必须包含腿1–腿4、每腿 J1–J4 共16个唯一关节，且角度、"
        "电机温度、驱动器温度均通过有限值和合理范围校验。状态字为0或角度为0°仍是设备真实值，"
        "会显示并记录；缺帧不会用0°C伪造。",
    )

    doc.add_page_break()
    doc.add_heading("4. 日志、路径与历史查看", level=1)
    add_table(
        doc,
        ["规则", "实现"],
        [
            ["启动", "SSH联通完成后自动创建会话文本并自动开始温度/角度检测"],
            ["采样/落盘", "界面接收5 Hz；首个完整帧立即写入，随后每5秒写一批完整16路"],
            ["时间", "每个数据点记录年月日、时分秒、毫秒与时区"],
            ["结束", "断联或应用关闭时写 ended_at、close_reason、snapshots 并关闭文件"],
            ["默认目录", r"用户未手选：D:\CD1关节测试日志\temperature_angle；D盘失败则用EXE所在目录"],
            ["手动更换", "历史窗口或主界面选择目录；旧日志先复制、SHA-256校验，再删除旧文件"],
            ["冲突保护", "目标同名时自动追加 migrated-N，不覆盖任何已存在记录"],
            ["最终兜底", "若D盘和EXE目录均不可写，使用当前用户本地数据目录，避免阻塞检测"],
        ],
        [2100, 7260],
    )
    add_body(
        doc,
        "历史窗口采用全屏布局，顶部提供搜索、刷新、选择日志目录、复制路径和温度阅读手册。"
        "选择会话后同时显示原始文本与二维温度图；曲线固定为16个关节各一条电机温度实线和一条"
        "驱动器温度虚线，共32条。时间轴使用有效记录序号映射，超过7.5秒的断点断开折线，"
        "不会因为中间无数据而产生大面积空白。",
    )

    doc.add_heading("5. 实机与回归验收证据", level=1)
    add_table(
        doc,
        ["场景", "时间/数量", "结果"],
        [
            ["主程序长连接", "12:09:39–12:22:46；150批", "16/16连续记录；用户断联正常收尾"],
            ["第2次重连", "12:26:46–12:27:53；12批", "重新创建独立文本；断联正常收尾"],
            ["第3次重连/服务恢复", "12:30:19–12:31:53；10批", "motion_master由inactive恢复；16/16正常"],
            ["标准RTPS精确采集", "39帧；约4.99 Hz", "完整16路；0解析错误"],
            ["厂家进程内存路径", "51帧；约4.73 Hz", "完整16路；0错误；采集助手退出无残留"],
            ["主窗口温度工作线程", "52帧；约4.90 Hz", "完整16路；工作线程/辅助进程残留0"],
            ["最终核心回归", "65项", "全部通过；另有路径/历史/布局专项38项通过"],
            ["主界面布局", "1366×768至1920×1080", "16单元同屏、无滚动、无裁切、无文字交叠"],
        ],
        [2450, 2450, 4460],
    )
    add_body(
        doc,
        "现存实机日志包含绝对角度、相对首帧角度、电机温度、驱动器温度和状态字。"
        "例如 12:09:39 会话保存150个批次，并于12:22:46以 user_disconnect 正常结束。",
    )

    doc.add_page_break()
    doc.add_heading("6. 最终 EXE 交付验收", level=1)
    add_table(
        doc,
        ["项目", "值"],
        [
            ["文件", EXE_PATH.name],
            ["大小", f"{exe_size:,} 字节"],
            ["SHA-256", exe_hash],
            ["独立启动", r"复制到深层嵌套目录，以 C:\Windows\Temp 为工作目录，--offline-smoke-test 退出码0"],
            ["内嵌上传输入", "7/swing_leg_run、swing_leg_run.ini、ECAN .deb、完整 payload 与 resources"],
            ["路径依赖", "不要求Python、源码目录或固定桌面路径；运行时资源从单文件包内解析"],
        ],
        [1900, 7460],
    )
    add_body(
        doc,
        "联通流程会分别校验并按需上传 ECAN 包与完整 /home/user/7，已存在且 SHA-256 一致的文件直接复用。"
        "温度辅助载荷随包内 payload 提供。",
    )

    doc.add_heading("7. 保留项与最终说明", level=1)
    add_numbered(doc, "未修改 Runtime7 的运动参数默认值、Kp/Kd、频率、幅值、中心或相位。")
    add_numbered(doc, "停止动作仍只向启动厂家程序的同一 SSH PTY 发送真实 Ctrl+C 字符 0x03。")
    add_numbered(doc, "本次验收未主动启动关节运动，避免为温度测试引入实体运动风险。")
    add_numbered(
        doc,
        "最终打包完成时 10.21.33.103 和 10.21.33.106 的 SSH 端口均不可达，因此未在最终哈希"
        "对应的 EXE 上再次执行在线握手；同日较早的三次实机主程序连接与多路径采集证据已完成。",
    )
    add_callout(
        doc,
        "交付建议",
        "首次在新电脑运行后连接设备，确认主界面显示“温度+角度 16/16 · 5 Hz”，等待至少10秒，"
        "再断联并从全屏历史窗口打开刚生成的文本。若手动更换目录，确认顶部路径已切换且旧会话"
        "数量保持不变。",
        color=AMBER,
    )

    doc.core_properties.title = "CD1温度与角度稳定采集接入及验收报告"
    doc.core_properties.subject = "CD1关节测试控制台温度、角度、日志与EXE验收"
    doc.core_properties.author = "CD1 项目组"
    doc.core_properties.keywords = "CD1, 温度, 角度, 日志, Runtime7, 验收"
    doc.core_properties.created = datetime(2026, 8, 7, 14, 30, 0)
    doc.core_properties.modified = datetime(2026, 8, 7, 14, 30, 0)

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPO_COPY.parent.mkdir(parents=True, exist_ok=True)
    doc.save(OUTPUT_PATH)
    shutil.copy2(OUTPUT_PATH, REPO_COPY)
    print(OUTPUT_PATH)
    print(REPO_COPY)


if __name__ == "__main__":
    build()
