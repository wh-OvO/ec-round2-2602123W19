from pathlib import Path
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT = Path(r"C:\Users\Lenovo\Desktop\elec_control\rm_arm\docs")
FONT = "Microsoft YaHei"
INK = RGBColor(23,32,51)
PURPLE = RGBColor(109,40,217)
RED = RGBColor(185,28,28)
MUTED = RGBColor(91,102,122)

def set_run(run, size=9.5, bold=False, color=INK):
    run.font.name = FONT
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement('w:rFonts'); rpr.insert(0,rfonts)
    for attr in ('w:ascii','w:hAnsi','w:eastAsia','w:cs'):
        rfonts.set(qn(attr), FONT)

def para(doc, text="", size=9.5, bold=False, color=INK, before=0, after=2, align=None):
    p = doc.add_paragraph()
    p.paragraph_format.space_before = Pt(before)
    p.paragraph_format.space_after = Pt(after)
    p.paragraph_format.line_spacing = 1.05
    if align is not None: p.alignment = align
    set_run(p.add_run(text),size,bold,color)
    return p

def heading(doc, text):
    p=doc.add_paragraph()
    p.paragraph_format.space_before=Pt(5);p.paragraph_format.space_after=Pt(2)
    set_run(p.add_run(text),12,True,PURPLE)
    return p

def shade(cell, fill):
    tcPr=cell._tc.get_or_add_tcPr();shd=OxmlElement('w:shd');shd.set(qn('w:fill'),fill);tcPr.append(shd)

def table(doc, headers, rows, widths, font_size=8.5):
    t=doc.add_table(rows=1, cols=len(headers));t.style='Table Grid';t.alignment=WD_TABLE_ALIGNMENT.CENTER
    t.autofit=False
    for i,w in enumerate(widths):
        t.columns[i].width=Cm(w)
    for i,h in enumerate(headers):
        c=t.rows[0].cells[i];c.width=Cm(widths[i]);shade(c,'EEF1F6');c.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
        p=c.paragraphs[0];p.paragraph_format.space_after=Pt(0);set_run(p.add_run(h),font_size,True)
    for row in rows:
        cells=t.add_row().cells
        for i,val in enumerate(row):
            cells[i].width=Cm(widths[i]);cells[i].vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            p=cells[i].paragraphs[0];p.paragraph_format.space_after=Pt(0);p.paragraph_format.line_spacing=1.0
            set_run(p.add_run(val),font_size,False)
    return t

def setup(doc, title):
    s=doc.sections[0];s.page_width=Cm(21.0);s.page_height=Cm(29.7)
    s.top_margin=Cm(0.9);s.bottom_margin=Cm(0.9);s.left_margin=Cm(1.0);s.right_margin=Cm(1.0)
    st=doc.styles['Normal'];st.font.name=FONT;st.font.size=Pt(9.5)
    st._element.rPr.rFonts.set(qn('w:eastAsia'),FONT)
    doc.core_properties.title=title
    doc.core_properties.subject='CVIR 电控二轮考核 5.3 设计说明草稿'
    doc.core_properties.author='项目会话'
    f=s.footer.paragraphs[0];f.alignment=WD_ALIGN_PARAGRAPH.CENTER
    set_run(f.add_run(title+' · 2026-11-29 · 第 '),7.5,False,MUTED)
    fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE');f._p.append(fld)

def add_pic(doc,path,width=16.6):
    p=doc.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_after=Pt(1);p.paragraph_format.space_before=Pt(0)
    p.add_run().add_picture(str(path),width=Cm(width))

def design_doc():
    doc=Document();setup(doc,'5.3 设计说明（草稿）')
    para(doc,'5.3 设计说明（草稿）',18,True,INK,0,1)
    para(doc,'Page 1：硬件系统 / 供电边界 / 四轴插补',9,False,MUTED,0,3)
    para(doc,'草稿，不可直接作为终稿：缺实际花销、开发板官方原理图/截图、安全检查实测值与实测臂长。J2/J3 型号、I²C 100kHz 与故障语义为已知不符合项。T6 未完成，状态图仅作补充。',8.5,False,RED,0,3)
    heading(doc,'1. 系统框图')
    add_pic(doc,ROOT/'system_block_diagram.png',12.8)
    para(doc,'控制与通信：ArmHost ↔ USB CDC ↔ STM32F103C8T6；执行：TIM2 CH1～CH4 → PA0～PA3 → J1～J4；传感：MPU6050 接 I²C1，AS5600 接 I²C2，当前均 100 kHz（不符合 400 kHz）；J2/J3 当前 MG90S（不符合统一 SG90）；数字/传感器 3.3 V 与舵机独立 5 V 分离，仅共地。',8.5,False,INK,0,1)
    heading(doc,'2. 插补算法与参数')
    add_pic(doc,ROOT/'interpolation_algorithm.png',12.8)
    para(doc,'核心：τ=t/T，q_j=q0_j+(qT_j−q0_j)s(τ)，四轴共用同一 s(τ) 保证同起同停；新目标从当前实际角续接。插补 5 ms/200 Hz，上报 20 ms/50 Hz，PWM 20 ms/50 Hz，TRAP r=0.2，回零 T=800 ms，最多补 3 拍。',8.5,False,INK,0,1)
    doc.add_page_break()

    para(doc,'优先级、采购与交付缺口',16,True,INK,0,1)
    para(doc,'Page 2：调度顺序 / 关键取舍 / BOM 待填',9,False,MUTED,0,3)
    heading(doc,'3. 优先级与关键取舍')
    add_pic(doc,ROOT/'priority_scheduling.png',16.5)
    para(doc,'• 裸机单循环：MPU 健康检查 → 传感器故障保护 → dispatch → 上电回零 → 5 ms 插补/关节 tick → 20 ms 状态/1 Hz 心跳 → 超时标志。',8.5,False,INK,0,1)
    para(doc,'• 安全保护 > 命令/模式转换 > 周期控制 > 遥测/日志；USB ISR 只维护环形缓冲，不直接写 PWM。',8.5,False,INK,0,1)
    para(doc,'• 急停关闭四路 PWM 并锁存；0x21=3 只解锁。MPU 丢线保持最后脉宽、AS5600 故障仅停 J1/bit4，均不符合任务书停止输出与 bit2+bit4 要求。0x20 越限钳位执行，0x34 越限拒绝。',8.5,False,INK,0,2)
    heading(doc,'4. 采购清单与实际花销（待用户据账单填写）')
    table(doc,['物料','型号/规格','数量','用途','单价(元)','实付(元)'],[
        ['主控板','STM32F103C8T6 Blue Pill','1','控制/通信','待填','待填'],
        ['舵机','J1/J4 SG90，J2/J3 MG90S（不合规）','4','机械臂','待填','待填'],
        ['磁编码器','AS5600','1','J1 角度反馈','待填','待填'],
        ['IMU','MPU6050','1','倾角/安全态','待填','待填'],
        ['舵机电源','12V→MP1584→5V（现场）','1套','独立供电','待填','待填'],
        ['线材/电阻/电容','含试错、返工、重复采购','若干','接线/上拉/去耦','待填','待填'],
    ],[2.5,5.0,1.3,3.5,2.2,2.2],8.0)
    heading(doc,'5. 附件与缺口')
    para(doc,'1. 实际单价/实付/试错返工金额：COST.md 已建立，金额待账单回填，禁止编数。',8.5,False,INK,0,0)
    para(doc,'2. 所选 Blue Pill 官方原理图 PDF 或官方链接，并截图标注 VBUS/5V/3V3/NRST/BOOT0 与本工程 IO。',8.5,False,INK,0,0)
    para(doc,'3. 《供电与接口安全检查表》实测值：各轨电压/电流、空闲 I²C 电平、上拉、保护器件、上电顺序。',8.5,False,INK,0,0)
    para(doc,'4. 实测臂长与 ArmHost 几何参数核对；当前 L1=43/L2=105 与上位机 105/95/42/44 尚未统一。',8.5,False,INK,0,0)
    para(doc,'5. 最新固件上板回归结果；七点 LUT、急停失能和新接线仍未完成整套复测；型号、400kHz 与故障语义需先整改。',8.5,False,INK,0,0)
    para(doc,'附件：供电与接口安全检查表（草稿）；现状状态转换图（补充，非 T6 完成证明）。',8.0,False,MUTED,2,0)
    doc.save(ROOT/'design_spec_5_3_draft_editable_2026-11-29.docx')

def checklist_doc():
    doc=Document();setup(doc,'供电与接口安全检查表（草稿）')
    para(doc,'供电与接口安全检查表（草稿）',17,True,INK,0,1)
    para(doc,'依据任务书 1.4/1.5；已知设计与待实测项分开，未测不填“通过”。',9,False,RED,0,3)
    rows=[
        ['取电路径','USB 5V/外部5V→板载稳压→3.3V；舵机独立12V→MP1584→5V','待查原理图；实测各轨电压/最大电流','待测'],
        ['稳压方式','板载3.3V稳压器件型号未确认；舵机侧为MP1584模块','待核LDO/DCDC型号、压差、温升','待测'],
        ['IO电平','本工程GPIO/I²C/USART信号按3.3V；禁止5V误接','待测；确认无5V容忍依赖/电平转换','待测'],
        ['舵机信号','PA0～PA3输出3.3V PWM，50Hz，500～2500µs','待测三档脉宽/电平；长线串阻待评估','待测'],
        ['电源隔离','舵机5V与主控/传感器3.3V分离，仅共地','待查大电流回流路径与共地点','待测'],
        ['调试器','ST-Link只接PA13/PA14/GND，不接3.3V/5V','待确认不对冲；禁止带电插拔','待测'],
        ['保护器件','保险丝/TVS/限流/续流二极管存在性未知','待查实物；无保护时用限流电源与检查极性','待测'],
        ['上电顺序','先共地→舵机上电→主控上电；断电反向','待实测记录；首次上电舵机保持关闭','待测'],
        ['I²C上拉','PB6/7与PB10/11各自上拉到3.3V，模块无上拉时4.7kΩ','待测空闲SDA/SCL≈3.3V，禁跨接','待测'],
        ['急停/堵转','急停关四路PWM，SG90可能下垂；堵转>2s先断电','演示前托住机械臂，运动范围无人','待测'],
    ]
    table(doc,['检查项','当前已知设计','待实测/待确认','结论'],rows,[2.0,6.1,6.1,2.2],8.5)
    heading(doc,'安全底线')
    para(doc,'• 舵机禁止从 Blue Pill 的 3.3V/5V 引脚取电。',9,False,INK,0,0)
    para(doc,'• 出现冒烟、异响、发烫立即断电；堵转超过 2 s 先断电再检查。',9,False,INK,0,0)
    para(doc,'• 夹爪/关节运动范围不得伸手；急停后 PWM 失能，机械臂可能下垂。',9,False,INK,0,2)
    heading(doc,'原理图标注待补')
    para(doc,'需贴入所选开发板的官方原理图截图，至少标出：USB VBUS、外部5V、3V3稳压、GND、NRST、BOOT0、PA0～PA3、PB6/7、PB10/11、PB0、PC13、PA11/12、PA13/14。',8.5,False,INK,0,3)
    para(doc,'检查人：__________　日期：__________　万用表/示波器型号：__________',8.5,False,MUTED,0,0)
    doc.save(ROOT/'power_interface_safety_checklist_draft_editable_2026-11-29.docx')

design_doc();checklist_doc()
print(ROOT/'design_spec_5_3_draft_editable_2026-11-29.docx')
print(ROOT/'power_interface_safety_checklist_draft_editable_2026-11-29.docx')
