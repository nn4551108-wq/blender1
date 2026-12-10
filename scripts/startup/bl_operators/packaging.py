# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Packaging creation, read-only discovery, and document-specific sidebar controls."""

from dataclasses import dataclass
import math
import unicodedata

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Menu, Operator, Panel
from bpy_extras.io_utils import ExportHelper, ImportHelper
from bl_packaging import catalog as _catalog


CATEGORIES = {
    'COMMON': "通用结构",
    'CARTON': "纸盒",
    'FLEXIBLE': "软包",
}


@dataclass(frozen=True)
class PackagingTerm:
    category: str
    label: str
    entity: str
    geometry: str
    parameters: str
    rules: str


# These are proposed domain mappings, not claims of ECMA / FEFCO compliance.
# Keep semantic roles separate even when their initial curves are coincident.
TERMS = {
    'PANEL': PackagingTerm(
        'COMMON', "面板 / 膜片", "Region",
        "带外环和可选内环的二维区域；关联独立的三维面或薄壳。",
        "局部坐标系、边界引用、厚度、材料、正反面。",
        "纸盒面板以刚性片为主；软包膜片需要保留未变形的参考几何。"),
    'CUT': PackagingTerm(
        'COMMON', "刀线 / 裁切边界", "Boundary(role=CUT)",
        "线段、圆弧或样条组成的有向曲线；切线与折线使用不同角色。",
        "端点、曲线参数、加工侧、切割工艺。",
        "形成轮廓时检查闭合、自交和短边；开放切口必须显式标记。"),
    'FOLD': PackagingTerm(
        'COMMON', "折线 / 折痕", "Joint(type=HINGE)",
        "两个面板之间的共享边段与有向转轴。",
        "相邻面板、折叠方向、目标角度、轴偏移、折叠顺序。",
        "统一角度与法向约定；有折线不等于已经求得可行的折叠路径。"),
    'DIMENSIONS': PackagingTerm(
        'COMMON', "成品尺寸 / 展开尺寸", "DimensionSpec",
        "参数与几何量之间的约束和依赖关系。",
        "长宽高、内尺寸 / 外尺寸 / 压线尺寸、单位、公差。",
        "不得混用尺寸基准；修改成品尺寸后需要重算相关结构。"),
    'MATERIAL': PackagingTerm(
        'COMMON', "材料 / 厚度 / 层合", "MaterialStack",
        "附着于区域的有序材料层；三维厚度沿表面法向表达。",
        "各层厚度、材料方向、力学属性与数据来源。",
        "几何厚度不代表已知材料行为；缺失参数时标记为外观预览。"),
    'ARTWORK': PackagingTerm(
        'COMMON', "印刷面 / 出血 / 安全区", "ArtworkMap + OffsetRegion",
        "二维印刷坐标到面板或膜片的映射，以及相对裁切边界的偏移区域。",
        "印刷正反面、出血距离、安全距离、套准基准。",
        "出血线不改变结构边界；偏移结果需处理拐角、自交和小区域。"),
    'CARTON_BODY': PackagingTerm(
        'CARTON', "盒身 / 主面 / 侧面", "RegionGroup",
        "由共享折边相连的面板集合，形成盒身的拓扑关系。",
        "长宽高、基准面、面板顺序、纸厚、尺寸基准。",
        "保留面板身份；改变尺寸后不能依靠面板数组下标恢复关联。"),
    'CARTON_FLAP': PackagingTerm(
        'CARTON', "摇盖 / 盖翼", "Region(role=FLAP) + Hinge",
        "附着于盒身边段的区域；轮廓可包含斜边、圆角和让位。",
        "盖翼深度、根部折线、轮廓、让位量。",
        "折叠方向和顺序独立存储；闭合后需检查干涉和间隙。"),
    'CARTON_TUCK': PackagingTerm(
        'CARTON', "插舌", "Region(role=TUCK) + Mate",
        "盖翼延伸的轮廓，与目标插入区域建立配合关系。",
        "舌宽、舌长、圆角、插入方向、配合间隙。",
        "插舌是区域；插口是切口或开孔，两者由配合关系连接。"),
    'CARTON_SLOT': PackagingTerm(
        'CARTON', "插口 / 锁口", "CutFeature + Mate",
        "开放切口或有面积的槽孔，附着在指定面板上。",
        "位置、长度、槽宽、端部形状、目标插舌。",
        "零宽切口与有宽槽孔分开表示；检查距折线和边界的余量。"),
    'CARTON_GLUE': PackagingTerm(
        'CARTON', "糊口 / 粘接襟片", "Region(role=GLUE_TAB) + Joint(type=GLUE)",
        "附着于盒身的襟片，以及与另一面板配对的粘接区域。",
        "襟片宽度、倒角、涂胶范围、目标区域、粘接面侧。",
        "糊口轮廓与涂胶范围分别存储；粘接约束不能替代根部折边。"),
    'CARTON_CREASE': PackagingTerm(
        'CARTON', "压痕 / 压线", "ProcessFeature(role=CREASE)",
        "附着于折线路径的加工特征，可带宽度或局部截面。",
        "压痕路径、压线宽度、工艺类型、材料方向。",
        "折叠运动轴和实际压痕工艺关联但不等同；参数需按材料与设备校准。"),
    'CARTON_GRAIN': PackagingTerm(
        'CARTON', "纸纹 / 楞向", "MaterialDirection",
        "材料局部坐标内的方向场，并映射到每个面板。",
        "方向角、材料类型、排版旋转限制。",
        "纸纹和瓦楞方向分别标注；它们不是单纯的显示箭头。"),
    'CARTON_ALLOWANCE': PackagingTerm(
        'CARTON', "纸厚补偿 / 折叠让位", "AllowanceRule",
        "按材料、尺寸基准与折叠关系修正面板尺寸、转轴或间隙。",
        "厚度、角度、折叠层数、经验系数、目标间隙。",
        "不直接套用金属钣金 K 因子；补偿规则必须可追溯、可校准。"),
    'CARTON_WINDOW': PackagingTerm(
        'CARTON', "开窗 / 贴窗", "InnerLoop + OptionalFilmRegion",
        "面板内环形成开孔；贴窗另建薄膜区域与粘接范围。",
        "窗口轮廓、边距、贴膜搭接量、粘接区域。",
        "开孔与贴膜是不同对象；需要检查剩余纸桥和折边间距。"),
    'FLEX_WEB': PackagingTerm(
        'FLEXIBLE', "膜幅 / 料带", "WebDomain",
        "沿走料方向参数化的二维材料域，可含重复单元。",
        "膜宽、节距、走料方向、分切边、重复数。",
        "区分单袋展开、膜幅排版和成品外形三个坐标与尺寸基准。"),
    'FLEX_SEAL': PackagingTerm(
        'FLEXIBLE', "封边 / 热封区", "Joint(type=HEAT_SEAL)",
        "两个膜面上的配对区域或边段，加上封合后的层间约束。",
        "封宽、配对对象、内外侧、封合顺序、工艺元数据。",
        "封合约束不同于折叠铰链；封合强度不能仅由几何推出。"),
    'FLEX_LAP': PackagingTerm(
        'FLEXIBLE', "搭接封", "Seam(type=LAP)",
        "两片膜边重叠，保留接触面的方向与层序。",
        "搭接宽度、配对边、层序、热封面侧。",
        "检查材料封合面是否兼容；不能只把两条边焊成一条。"),
    'FLEX_FIN': PackagingTerm(
        'FLEXIBLE', "鳍形封 / 背封", "Seam(type=FIN)",
        "两侧膜边的内表面配对，形成鳍片，可再向一侧倒伏。",
        "鳍片宽度、封合范围、接缝位置、倒伏方向。",
        "背封位置不唯一决定接缝结构；需明确鳍形封或搭接封。"),
    'FLEX_GUSSET': PackagingTerm(
        'FLEXIBLE', "风琴褶 / 插边", "PleatGroup",
        "多条折线与其间膜区构成的折入结构，保存未变形参考状态。",
        "展开褶深、折线位置、折入方向、层序。",
        "褶深的尺寸口径必须说明；成形时需处理多层接触与自碰撞。"),
    'FLEX_BOTTOM': PackagingTerm(
        'FLEXIBLE', "底褶 / 底撑", "BottomAssembly",
        "底部膜片、折入区域、曲线或直线封边构成的连接图。",
        "底撑形式、展开深度、底封轮廓、膜片连接关系。",
        "不同袋底结构分别建模；不能把所有底撑都视为同一个矩形。"),
    'FLEX_ZIPPER': PackagingTerm(
        'FLEXIBLE', "拉链 / 自封条", "Closure(type=ZIPPER)",
        "成对的路径和截面，分别附着于两个膜面。",
        "位置、有效长度、截面、启闭状态、端部止封。",
        "开启与闭合状态改变连接约束；外观线条不等同于功能结构。"),
    'FLEX_NOTCH': PackagingTerm(
        'FLEXIBLE', "易撕口 / 易撕线", "TearFeature",
        "边界缺口、穿孔路径或弱化线，保留各自加工类型。",
        "位置、缺口轮廓、孔距、弱化深度、目标撕裂方向。",
        "几何只定义加工位置；真实撕裂行为需要材料数据和试验。"),
    'FLEX_SPOUT': PackagingTerm(
        'FLEXIBLE', "吸嘴 / 焊接座", "RigidPart + SealInterface",
        "刚性零件加薄膜开孔、安装基准和封合配合区域。",
        "零件模型、位置姿态、孔径、焊接轮廓、密封侧。",
        "刚性零件与柔性膜面分别求解；检查孔口、封合区和装配干涉。"),
    'FLEX_REGISTER': PackagingTerm(
        'FLEXIBLE', "走料方向 / 套印标记", "WebFrame + RegistrationMark",
        "二维料带的有向坐标系和附着于该坐标系的定位图形。",
        "MD / TD 方向、节距、标记位置、套印偏移。",
        "印刷映射和分切排版共用基准；调整袋型后保留定位关系。"),
    'FLEX_THREE_SIDE': PackagingTerm(
        'FLEXIBLE', "三边封袋", "Template(regions + seal_graph)",
        "基础示例采用前后两张膜片，三边封合，一边留作开口。",
        "袋宽、袋高、封宽、开口边、两片膜的配对关系。",
        "这是明确选定的模板结构；保留后续封口工序，不从名称推断工艺。"),
    'FLEX_PILLOW': PackagingTerm(
        'FLEXIBLE', "枕式袋", "Template(web + longitudinal_seam + end_seals)",
        "料带卷成筒，形成纵封和两端横封；充填后由膜面成形。",
        "膜幅、节距、纵封类型、横封宽度、充填条件。",
        "袋宽、膜幅、容积之间不是固定的一步换算；外观预览需标注假设。"),
    'FLEX_STANDUP': PackagingTerm(
        'FLEXIBLE', "自立袋", "Template(body + bottom_assembly + seals)",
        "前后膜片、底撑组件与封合图；可附加拉链或吸嘴。",
        "袋宽、袋高、底撑结构、封边轮廓、闭合件。",
        "名称不能唯一决定底封结构；先选结构变体，再生成几何。"),
    'FLEX_FLAT_BOTTOM': PackagingTerm(
        'FLEXIBLE', "平底袋 / 方底袋", "Template(multi_region + pleats + seals)",
        "多个膜区、侧褶、底面与封合关系构成的装配结构。",
        "各面尺寸、底面轮廓、褶深、层序、实际制袋结构。",
        "行业叫法可能重叠；需要明确膜片数量与封边拓扑，不能仅按名称生成。"),
    'FLEX_FORMING': PackagingTerm(
        'FLEXIBLE', "充填 / 鼓胀 / 褶皱", "FormingState",
        "参考膜片到变形薄壳的状态映射，附加接触、压力或体积条件。",
        "材料本构、压力或充填量、重力、接触、预应变。",
        "体积与压力通常选一种控制方式；不能从一个尺寸值唯一确定袋形。"),
}


@dataclass(frozen=True)
class PackagingRoute:
    label: str
    goal: str
    steps: tuple[str, ...]
    acceptance: str
    boundary: str


ROUTES = {
    'OVERVIEW': PackagingRoute(
        "综合软件：共享底座与分期",
        "统一术语、参数和连接关系，按对象类型采用不同求解器。",
        (
            "P0 已完成：只读术语与路线说明，冻结 30 项术语。",
            "P1 / P2 已完成：六对象文档、两个二维样例、稳定角色和草图 UID。",
            "已验收手算端点表、尺寸重算、保存重开、引用检查与 SVG / 平面 UV。",
            "P3 首段已完成：共用业务标记、零厚度派生网格和可关键帧的折起量 t。",
            "直插口八组、反插口两组：新刀模、C++ 有限压痕与层序、全部实体和路径分项通过。",
            "分类目录分开记录结构、连接、开启特征、材料工艺；实例规格和验证等级单列。",
            "三边封封合外观、易开上盖及套盒 / 抽屉盒 / 实心纸板邮寄盒已接入。",
            "P5：印刷映射、拼版、生产输出与校准后的检查规则。",
        ),
        "插口盒可从刀模连续折起并倒放；两套端点表、闭合距离和引用失效均有测试。",
        "旧未补偿刀模的穿透回归保留；软包现为封合外观预览，物理校准暂缓，路线三、四继续只读。"),
    'CARTON': PackagingRoute(
        "路线一：草图 → 纸盒结构 → 折叠",
        "把线稿组织成面板、切线、折线、插接和粘接关系。",
        (
            "二维轮廓整理与区域提取，给实体建立稳定 ID。",
            "从一个明确结构的插口盒模板开始，声明尺寸口径与补偿规则。",
            "刚性面板绕有向铰链转动，保存折叠顺序与目标角度。",
            "加入厚度、层序、碰撞和闭合间隙，再做其他盒型。",
        ),
        "改尺寸后展开图与折叠状态一致；无断边，干涉可定位到具体面板。",
        "纸厚补偿需校准；显示成盒不等于已验证可加工或符合盒型标准。"),
    'FLEXIBLE': PackagingRoute(
        "路线二：膜片 / 封边 → 软包成形",
        "用参考膜片、封合图和材料模型表达袋型。",
        (
            "三边封参考膜片、封合外观和印刷对位已接入；均标为未经材料校准的预览。",
            "已提供侧风琴褶、独立底褶和矩形独立底膜自立外观；封合强度与材料工艺尚未校准。",
            "保留膜幅、节距、层序、封合面侧和尺寸基准。",
            "先提供标明假设的几何外观预览，再引入薄壳与封合约束。",
            "加入充填条件、重力、自碰撞、材料校准和成形质量诊断。",
        ),
        "二维膜片可追溯到三维表面；封边配对正确；输出区分预览与求解结果。",
        "软包不能只用纸盒的刚性铰链求解；容积、封合强度和褶皱需另行验证。"),
    'UNFOLD': PackagingRoute(
        "路线三：三维模型 → 展开 / 纸模",
        "从三维表面构造接缝、展开片和装配对应关系。",
        (
            "先处理多面体和可展曲面，选择切缝并建立二维展开片。",
            "检查展开重叠，加入片编号、对应边和粘贴边。",
            "对不可展曲面提供分片、应变与失真反馈。",
            "将展开片接回统一的材料、印刷和输出流程。",
        ),
        "对应边长度与装配关系可追溯；输出重叠和展开误差报告。",
        "双曲率曲面通常不能无失真展开；纸模三角片不自动成为可生产包装。"),
    'ORIGAMI': PackagingRoute(
        "路线四：折痕图 → 折纸与机构探索",
        "从山折、谷折和切线研究折叠可行性与运动路径。",
        (
            "研究 FOLD 数据交换，保留顶点、边、面和折线角色。",
            "先验证简单无环铰链树，再处理多折痕顶点与闭环兼容。",
            "保留求解失败、约束冲突和碰撞状态。",
            "将验证后的折叠结构转成包装模板候选。",
        ),
        "已知可折样例能连续运动；冲突案例明确失败，不靠面板穿透得到结果。",
        "无厚度折纸条件不能替代纸板工艺验证；局部条件也不是全局可折证明。"),
    'PRODUCTION': PackagingRoute(
        "路线五：结构 → 印刷 → 生产交付",
        "让结构、图案、材料与制造信息共享同一组引用。",
        (
            "二维印刷坐标与三维面板对应，处理正反面、出血和套准。",
            "按纸纹或走料方向约束拼版，统计材料与封合区域。",
            "先输出带角色信息的 SVG 与版本化数据，再评估 DXF、PDF 等适配。",
            "建立材料、设备与客户规则；使用实物打样校准。",
        ),
        "尺寸、线型、层、比例、印刷朝向和结构编号可核对，输出可被下游复核。",
        "商业格式、盒型库和标准的兼容性与使用权限需分别核实。"),
}

_TERM_ITEMS = tuple(
    (key, "{:s} · {:s}".format(CATEGORIES[term.category], term.label), term.geometry)
    for key, term in TERMS.items()
)
_ROUTE_ITEMS = tuple((key, route.label, route.goal) for key, route in ROUTES.items())


def _wrapped_lines(text, columns=76):
    """Wrap CJK labels by display width rather than the number of code points."""
    for paragraph in text.splitlines():
        line = ""
        width = 0
        for character in paragraph:
            advance = 2 if unicodedata.east_asian_width(character) in {'W', 'F'} else 1
            if line and width + advance > columns:
                yield line
                line = ""
                width = 0
            line += character
            width += advance
        yield line


def _draw_text(layout, text, columns=72):
    for line in _wrapped_lines(text, columns=columns):
        layout.label(text=line)


def _draw_section(layout, title, text, columns=72):
    box = layout.box()
    box.label(text=title)
    _draw_text(box, text, columns=columns)


class PACKAGING_OT_term_info(Operator):
    """查看术语对应的几何对象、参数和约束；当前不创建模型"""

    bl_idname = "packaging.term_info"
    bl_label = "包装术语 → 几何表示"

    term_id: EnumProperty(name="专业术语", items=_TERM_ITEMS)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "term_id", text="术语")
        term = TERMS[self.term_id]
        _draw_section(layout, "几何对象", term.entity + "\n" + term.geometry)
        _draw_section(layout, "需要的参数", term.parameters)
        _draw_section(layout, "关系与校验", term.rules)
        _draw_text(layout, "P0 术语映射 · 当前仅供查看，不生成几何。")

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=720)

    def execute(self, _context):
        return {'FINISHED'}


ROUTE_STATUS = {
    'OVERVIEW': '已有插口盒、易开特征、套盒、抽屉盒、实心纸板邮寄盒，以及四角钉合 / 挡帽折耳锁销托盘；软包已有选定袋型外观、独立弧封底、单轨拉链和未加盖开口吸嘴。各模板分别验收，不代表通用结构或制造认证。',
    'CARTON': '已有带厚度几何、末帧实体检查和分项路径验收；抽屉盒抽拉为全跨件纯平移连续检查，4D 已挂接到明确的四角搭接托盘并验收整盒接触与止退。未保证全部旋转配对连续无碰撞，保持力未经校准。',
    'FLEXIBLE': '三边封、四膜侧风琴褶、独立底褶及矩形独立底膜自立外观支持固定、充气和抽空外观；工况皱纹只在派生网格。另有卷口铁丝封、单膜搭接筒袋、独立弧封底、单轨 T/C 拉链和前膜开孔法兰吸嘴。后者为指定启闭或固定安装外观，吸嘴未加盖；保留封带、顶部开口与原平面 UV。均未校准，不代表压力、气量、灌装容量或生产验收。',
    'UNFOLD': 'R3-0 / R3-1 已验证，R3-2 的独立纸模命令已开放。R3-3 已有源面逐角 UV、单张 PNG、纹理纸片及毫米 SVG；切边略外扩，粘贴边留白，换图或改 UV 后旧纹理失效。入口在「包装 → 纸模」，编辑和纹理在 N 侧栏「纸模」。装配动画和追加切缝建议尚未开始；布局和纹理通过不代表制造或碰撞通过。',
    'ORIGAMI': '未开始实现，仅有只读术语和路线说明；没有 FOLD 导入、折纸求解或可折性验收命令。',
    'PRODUCTION': '已有毫米 SVG、文档 JSON、印刷对位模板及整页图像载入 / 清除。UV 对位已实现；拼版、色彩打样和生产校准未实现。',
}


class PACKAGING_OT_route_info(Operator):
    """查看综合包装软件的探索路线、验收条件和当前实现范围"""

    bl_idname = "packaging.route_info"
    bl_label = "包装软件探索与计划"

    route_id: EnumProperty(name="探索路线", items=_ROUTE_ITEMS)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, "route_id", text="路线")
        route = ROUTES[self.route_id]
        _draw_section(layout, "当前实现", ROUTE_STATUS[self.route_id])
        _draw_section(layout, "目标", route.goal)
        box = layout.box()
        box.label(text="实施顺序")
        for index, step in enumerate(route.steps, 1):
            _draw_text(box, "{:d}. {:s}".format(index, step))
        _draw_section(layout, "验收标准", route.acceptance)
        _draw_section(layout, "范围与限制", route.boundary)
        _draw_text(layout, "几何验收与材料物理校准分别记录；封合外观仍为未经校准的预览。")

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=760)

    def execute(self, _context):
        return {'FINISHED'}


def _draw_terms(layout, category):
    layout.operator_context = 'INVOKE_DEFAULT'
    for key, term in TERMS.items():
        if term.category == category:
            layout.operator("packaging.term_info", text=term.label).term_id = key


class VIEW3D_MT_packaging_common(Menu):
    bl_label = "通用术语 → 几何"

    def draw(self, _context):
        _draw_terms(self.layout, 'COMMON')


class VIEW3D_MT_packaging_carton(Menu):
    bl_label = "纸盒术语 → 几何"

    def draw(self, _context):
        _draw_terms(self.layout, 'CARTON')


class VIEW3D_MT_packaging_flexible(Menu):
    bl_label = "软包术语 → 几何"

    def draw(self, _context):
        _draw_terms(self.layout, 'FLEXIBLE')


class VIEW3D_MT_packaging_routes(Menu):
    bl_label = "路线与当前范围（只读）"

    def draw(self, _context):
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        layout.operator("packaging.route_info", text="综合规划与当前范围…").route_id = 'OVERVIEW'
        layout.separator()
        for key, route in ROUTES.items():
            if key != 'OVERVIEW':
                suffix = "（纸模可用）" if key == 'UNFOLD' else "（未开始）" if key == 'ORIGAMI' else ""
                layout.operator("packaging.route_info", text=route.label+suffix).route_id = key


class VIEW3D_MT_packaging_terms(Menu):
    bl_label = "术语（只读）"

    def draw(self, _context):
        self.layout.menu("VIEW3D_MT_packaging_common")
        self.layout.menu("VIEW3D_MT_packaging_carton")
        self.layout.menu("VIEW3D_MT_packaging_flexible")


class VIEW3D_MT_packaging(Menu):
    bl_label = "包装"

    def draw(self, _context):
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        layout.menu("VIEW3D_MT_packaging_new_carton")
        layout.menu("VIEW3D_MT_packaging_new_pouch")
        layout.menu("VIEW3D_MT_papermodel")
        layout.separator()
        layout.menu("VIEW3D_MT_packaging_catalog")
        layout.menu("VIEW3D_MT_packaging_terms")
        layout.menu("VIEW3D_MT_packaging_routes")


_CARTON_INPUTS = (
    'INNER_LENGTH', 'INNER_WIDTH', 'INNER_HEIGHT', 'THICKNESS', 'GLUE_WIDTH', 'TUCK_DEPTH',
    'TUCK_CHAMFER', 'DUST_DEPTH', 'DUST_CHAMFER', 'GLUE_BEVEL',
)
_POUCH_INPUTS = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH', 'LAYOUT_GAP')


def _adapter():
    from bl_packaging import blender as adapter
    return adapter


def _active_packaging(context):
    return context.mode == 'OBJECT' and _adapter().root_for(context) is not None


def _frame_planar(context):
    if context.area is not None and context.area.type == 'VIEW_3D':
        region = next((item for item in context.area.regions if item.type == 'WINDOW'), None)
        if region is not None:
            with context.temp_override(region=region):
                bpy.ops.view3d.view_axis(type='TOP')
                bpy.ops.view3d.view_selected()


class PACKAGING_OT_catalog_info(Operator):
    """按结构、连接、开启特征和材料工艺查看目录及实际支持范围"""

    bl_idname = 'packaging.catalog_info'
    bl_label = '包装结构与分类目录'

    entry_id: EnumProperty(name='目录项', items=tuple(
        (key, entry.label, entry.validation) for key, entry in _catalog.ENTRIES.items()))

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, 'entry_id')
        entry = _catalog.ENTRIES[self.entry_id]
        _draw_section(layout, '结构 / 连接', entry.label+'；'+('、'.join(entry.connections) or '待定义'))
        _draw_section(layout, '开启 / 加工特征', '、'.join(entry.features) or '未附加开启特征')
        _draw_section(layout, '材料 / 工艺', entry.material_process)
        _draw_section(layout, '规格与尺寸基准', entry.dimension_basis)
        _draw_section(layout, '验证等级与当前范围', entry.validation)
        _draw_section(layout, '行业目录', entry.standard_reference)
        if entry.ui_template in ('SLEEVE','DRAWER','MAILER'):
            layout.operator_context = 'INVOKE_DEFAULT'
            layout.operator('packaging.structural_dimensions', text='新建'+entry.label+'…').structure=entry.ui_template
        elif entry.ui_template and entry.ui_template.startswith('CONNECTION_'):
            props = layout.operator('packaging.connection_dimensions', text='新建'+entry.label+'…')
            props.action = 'NEW'
            props.kind = entry.ui_template[11:]
        elif entry.ui_template == 'ROLL_TOP':
            layout.operator_context = 'INVOKE_DEFAULT'
            layout.operator('packaging.roll_top', text='新建三边封并添加卷口铁丝封…').action = 'NEW'
        elif entry.ui_template and entry.ui_template.startswith('SOFTBAG_'):
            layout.operator_context = 'INVOKE_DEFAULT'
            layout.operator('packaging.softbag_dimensions', text='新建'+entry.label+'…').variant = entry.ui_template[8:]
        elif entry.ui_template:
            layout.operator_context = 'INVOKE_DEFAULT'
            props = layout.operator('packaging.planar_dimensions', text='新建'+entry.label+'…')
            props.action = 'NEW'
            props.template = entry.ui_template
            props.compensated = entry.compensation_profile is not None
            props.easy_open = entry.feature_profile is not None
        else:
            layout.label(text='后续第 {:d} 轮；当前只读'.format(entry.next_increment))
        _draw_text(layout, '四个维度可组合；实例规格和验证等级单列。材料物理校准暂缓。')

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=760)

    def execute(self, _context):
        return {'FINISHED'}


class VIEW3D_MT_packaging_catalog(Menu):
    bl_label = '结构目录'

    def draw(self, _context):
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        entries = _catalog.ENTRIES
        groups = (
            ('可生成结构', [key for key, e in entries.items() if e.ui_template and not e.feature_profile
                            and e.ui_template != 'ROLL_TOP' and not e.ui_template.startswith('CONNECTION_')]),
            ('可用附加特征 · 不是独立盒型', [key for key, e in entries.items()
                                        if e.feature_profile or e.ui_template == 'ROLL_TOP']),
            ('可用连接试件 · 不是独立盒型', [key for key, e in entries.items()
                                        if e.ui_template and e.ui_template.startswith('CONNECTION_')]),
            ('计划 · 只读', [key for key, e in entries.items() if not e.ui_template]),
        )
        for title, keys in groups:
            layout.label(text=title)
            for key in keys:
                entry = entries[key]
                suffix = '…' if entry.ui_template else '（计划 · 只读）'
                layout.operator('packaging.catalog_info', text=entry.label+suffix).entry_id = key
            layout.separator()


class PACKAGING_OT_planar_dimensions(Operator):
    """创建或重算冻结变体的二维结构；尺寸单位 mm，派生尺寸由原生草图求解"""

    bl_idname = "packaging.planar_dimensions"
    bl_label = "包装二维参数（mm）"

    action: EnumProperty(items=(('NEW', '新建', ''), ('EDIT', '重算当前文档', '')), options={'HIDDEN'})
    template: EnumProperty(name="冻结变体", items=(
        ('CARTON', '直插口盒 · 上下同向 / 防尘翼 / 左糊口', ''),
        ('REVERSE_CARTON', '反插口盒 · 上下反向 / 防尘翼 / 左糊口', ''),
        ('POUCH', '三边封 · 两张矩形膜片 / 顶部开口', ''),
    ))
    document_id: StringProperty(options={'HIDDEN'})
    advanced: BoolProperty(name="轮廓参数与排版间距", default=False)
    compensated: BoolProperty(name="有限压痕与净空样机（使用新刀模）", default=False)
    easy_open: BoolProperty(name="上盖撕拉带 / 启动缺口 / 保留起拉片", default=False)
    open_strip_width: FloatProperty(name="撕拉带宽", default=6, min=.001, precision=3)
    open_notch_depth: FloatProperty(name="启动缺口深", default=2, min=.001, precision=3)
    open_notch_half_height: FloatProperty(name="V 缺口半高", default=.5, min=.001, precision=3)
    open_edge_margin: FloatProperty(name="狭槽端部留边", default=4, min=.001, precision=3)
    open_bridge: FloatProperty(name="孔间纸桥宽", default=2, min=.001, precision=3)
    open_kerf: FloatProperty(name="狭槽去料宽", default=.2, min=.001, precision=3)
    open_tape_width: FloatProperty(name="内面胶带位置宽（零厚度指南）", default=3, min=.001, precision=3)
    bend_width: FloatProperty(name="展开弯曲区宽", default=1, min=.001, precision=3)
    compressed_caliper: FloatProperty(name="压后厚度（未校准输入）", default=.2, min=.001, precision=3)
    inner_length: FloatProperty(name="内长", default=80, min=0.001, precision=3)
    inner_width: FloatProperty(name="内宽", default=50, min=0.001, precision=3)
    inner_height: FloatProperty(name="内高", default=120, min=0.001, precision=3)
    thickness: FloatProperty(name="公称纸厚", default=0.4, min=0.001, precision=3)
    glue_width: FloatProperty(name="糊口宽", default=12, min=0.001, precision=3)
    tuck_depth: FloatProperty(name="插舌深度", default=15, min=0.001, precision=3)
    tuck_chamfer: FloatProperty(name="插舌倒角", default=4, min=0.001, precision=3)
    dust_depth: FloatProperty(name="防尘翼深度", default=22, min=0.001, precision=3)
    dust_chamfer: FloatProperty(name="防尘翼倒角", default=3, min=0.001, precision=3)
    glue_bevel: FloatProperty(name="糊口斜切高度", default=4, min=0.001, precision=3)
    pouch_width: FloatProperty(name="膜片外裁切宽", default=150, min=0.001, precision=3)
    pouch_height: FloatProperty(name="膜片外裁切高", default=220, min=0.001, precision=3)
    seal_width: FloatProperty(name="左 / 右 / 底封宽", default=8, min=0.001, precision=3)
    layout_gap: FloatProperty(name="两片显示间距（不改变 UV）", default=20, min=0.001, precision=3)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def invoke(self, context, _event):
        if self.action == 'EDIT':
            root = _adapter().root_for(context)
            if root is None:
                self.report({'ERROR'}, "请先选择一个包装草图")
                return {'CANCELLED'}
            from bl_packaging import templates
            document = _adapter().load(root)
            from bl_packaging import softbag, structures
            if softbag.selected(document):
                return bpy.ops.packaging.softbag_dimensions('INVOKE_DEFAULT', action='EDIT')
            if structures.selected(document):
                return bpy.ops.packaging.structural_dimensions('INVOKE_DEFAULT',action='EDIT')
            from bl_packaging import compensation, easy_open
            self.compensated = compensation.selected(document) is not None
            self.easy_open = easy_open.selected(document) is not None
            if self.easy_open:
                for key, _value, _unit in easy_open.PRIMARY:
                    setattr(self, key.lower(), document.parameters[key].value)
            if self.compensated:
                self.bend_width = document.parameters['BEND_WIDTH'].value
                self.compressed_caliper = document.parameters['COMPRESSED_CALIPER'].value
            self.template = ('REVERSE_CARTON' if document.template_id == templates.REVERSE_CARTON else
                             'CARTON' if document.template_id == templates.CARTON else 'POUCH')
            self.document_id = document.object_id
            for role in (_CARTON_INPUTS if self.template != 'POUCH' else _POUCH_INPUTS):
                setattr(self, role.lower(), document.parameters[role].value)
        return context.window_manager.invoke_props_dialog(self, width=620)

    def draw(self, _context):
        layout = self.layout
        row = layout.row()
        row.enabled = self.action != 'EDIT'
        row.prop(self, 'template', text="变体")
        if self.template != 'POUCH':
            if self.template == 'REVERSE_CARTON':
                layout.label(text='反插口：有限压痕与净空刀模；上插背面、下插正面')
            else:
                row = layout.row()
                row.enabled = self.action != 'EDIT'
                row.prop(self, 'compensated')
            if self.compensated or self.template == 'REVERSE_CARTON':
                layout.prop(self, 'bend_width')
                layout.prop(self, 'compressed_caliper')
            row = layout.row()
            row.enabled = self.action != 'EDIT'
            row.prop(self, 'easy_open')
            if self.easy_open:
                from bl_packaging import easy_open
                for key, _value, _unit in easy_open.PRIMARY:
                    layout.prop(self, key.lower())
                _draw_text(layout, '20 个真实去料槽；胶带仅内面位置指南。无撕裂动画或断裂力标定。')
        names = _CARTON_INPUTS[:5] if self.template != 'POUCH' else _POUCH_INPUTS[:3]
        for name in names:
            layout.prop(self, name.lower())
        layout.prop(self, 'advanced')
        if self.advanced:
            for name in (_CARTON_INPUTS[5:] if self.template != 'POUCH' else _POUCH_INPUTS[3:]):
                layout.prop(self, name.lower())
        if self.template != 'POUCH':
            _draw_text(layout, "展开态压线中心线 · 纸纹沿盒高 · 糊口贴于左侧壁内侧。")
            _draw_text(layout, "纸厚驱动实体预览；刀模补偿系数仍为 0，未经校准。")
        else:
            _draw_text(layout, "前后膜内面对内面封合，侧封与底封在角部允许设计重叠。")
            _draw_text(layout, "未封尺寸是平面名义区域，不是成袋尺寸或容积。")

    def execute(self, context):
        from bl_packaging import compensation, easy_open, templates
        try:
            if self.action == 'EDIT':
                root = _adapter().root_for(context)
                if root is None:
                    raise ValueError('请先选择包装草图')
                existing = _adapter().load(root)
                from bl_packaging import softbag
                if softbag.selected(existing):
                    raise ValueError('请使用软包尺寸编辑；不能将多膜片文档按三边封重算')
                self.compensated = compensation.selected(existing) is not None
                self.easy_open = easy_open.selected(existing) is not None
                if self.document_id and existing.object_id != self.document_id:
                    raise ValueError('活动包装文档已变更，请重新打开参数窗口')
                self.template = ('REVERSE_CARTON' if existing.template_id == templates.REVERSE_CARTON else
                                 'CARTON' if existing.template_id == templates.CARTON else 'POUCH')
            if self.template == 'REVERSE_CARTON':
                self.compensated = True
            if self.template != 'POUCH' and self.easy_open:
                self.compensated = True
            inputs = _CARTON_INPUTS if self.template != 'POUCH' else _POUCH_INPUTS
            if self.template != 'POUCH' and self.compensated:
                inputs += ('BEND_WIDTH', 'COMPRESSED_CALIPER')
            if self.template != 'POUCH' and self.easy_open:
                inputs += tuple(key for key, _value, _unit in easy_open.PRIMARY)
            changes = {role: getattr(self, role.lower()) for role in inputs
                       if self.action == 'NEW' or self.properties.is_property_set(role.lower())}
            if self.action == 'EDIT':
                document = _adapter().recalculate(context, root, changes)
            else:
                template = getattr(templates, self.template)
                profile = (compensation.REVERSE_PROFILE if self.template == 'REVERSE_CARTON' else
                           compensation.PROFILE if self.template == 'CARTON' and self.compensated else None)
                _root, document = _adapter().create(context, template, changes, compensation_profile=profile,
                                                    easy_open_profile=(easy_open.PROFILE if self.easy_open and
                                                                       self.template != 'POUCH' else None))
            if self.action == 'NEW':
                _frame_planar(context)
            self.report({'INFO'}, "二维结构已重算：{:d} 个区域，{:d} 条边界".format(
                len(document.regions), len(document.boundaries)))
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_softbag_dimensions(Operator):
    """独立参考膜片、设计褶和逐层封合；毫米尺寸由原生草图求解"""
    bl_idname = 'packaging.softbag_dimensions'
    bl_label = '软包膜片与封合尺寸'
    bl_options = {'REGISTER'}

    action: EnumProperty(items=(('NEW', '新建', ''), ('EDIT', '编辑', '')), default='NEW')
    variant: EnumProperty(items=(('SIDE', '侧风琴褶 · 四张独立膜片', ''),
                                  ('BOTTOM', '底褶 · 独立底膜', ''),
                                  ('STAND', '自立外观 · 矩形独立底膜', ''),
                                  ('ARC', '弧封底褶 · 独立底膜', ''),
                                  ('ZIPPER', '三边封 · 单轨 T/C 拉链', ''),
                                  ('SPOUT', '三边封 · 前膜开孔吸嘴（未加盖）', ''),
                                  ('TUBE', '单膜筒状 · 搭接纵封', '')), default='SIDE')
    document_id: StringProperty(options={'HIDDEN'})
    pouch_width: FloatProperty(name='前后膜外裁切宽（mm）', default=150, min=.001, precision=3)
    pouch_height: FloatProperty(name='前后膜外裁切高（mm）', default=220, min=.001, precision=3)
    gusset_width: FloatProperty(name='褶膜展开总宽（mm）', default=40, min=.001, precision=3)
    lap_width: FloatProperty(name='纵向搭接宽（mm）', default=12, min=.001, precision=3)
    seal_width: FloatProperty(name='封带宽（mm）', default=8, min=.001, precision=3)
    layout_gap: FloatProperty(name='二维膜片间距（mm）', default=20, min=.001, precision=3)
    arc_rise: FloatProperty(name='底弧侧端抬高（mm）', default=12, min=.001, precision=3)
    rail_scale: FloatProperty(name='T/C 型材缩放', default=1, min=.01, precision=3)
    zip_margin: FloatProperty(name='轨中心距上口（mm）', default=20, min=.001, precision=3)
    end_taper: FloatProperty(name='每端压平过渡（mm）', default=3, min=.001, precision=3)
    spout_inner_radius: FloatProperty(name='吸嘴内半径（mm）', default=5, min=.001, precision=3)
    spout_outer_radius: FloatProperty(name='管壁外半径（mm）', default=7, min=.001, precision=3)
    spout_hole_clearance: FloatProperty(name='前膜孔径向净空（mm）', default=.2, min=.001, precision=3)
    spout_flange_radius: FloatProperty(name='内置法兰外半径（mm）', default=15, min=.001, precision=3)
    spout_flange_thickness: FloatProperty(name='法兰厚度（mm）', default=2, min=.001, precision=3)
    spout_length: FloatProperty(name='管口外伸长（mm）', default=14, min=.001, precision=3)
    spout_depth: FloatProperty(name='安装垫距中面（mm）', default=12, min=.001, precision=3)
    spout_margin: FloatProperty(name='吸嘴中心距上口（mm）', default=35, min=.001, precision=3)

    def invoke(self, context, _event):
        from bl_packaging import softbag, tube
        if self.action == 'EDIT':
            root = _adapter().root_for(context)
            if root is None or not (softbag.selected(_adapter().load(root)) or tube.selected(_adapter().load(root))):
                self.report({'ERROR'}, '请选择多膜片软包文档')
                return {'CANCELLED'}
            doc = _adapter().load(root)
            self.variant = {softbag.SIDE: 'SIDE', softbag.BOTTOM: 'BOTTOM', softbag.STAND: 'STAND',
                            softbag.ARC: 'ARC', softbag.ZIPPER: 'ZIPPER', softbag.SPOUT: 'SPOUT',
                            tube.TEMPLATE: 'TUBE'}[doc.template_id]
            self.document_id = doc.object_id
            from bl_packaging import arc_bottom, spout, zipper
            for key in (spout.PRIMARY if self.variant == 'SPOUT' else zipper.PRIMARY if self.variant == 'ZIPPER' else tube.PRIMARY if self.variant == 'TUBE' else arc_bottom.PRIMARY if self.variant == 'ARC' else softbag.PRIMARY):
                setattr(self, key.lower(), doc.parameters[key].value)
        return context.window_manager.invoke_props_dialog(self, width=660)

    def draw(self, _context):
        row = self.layout.row()
        row.enabled = self.action == 'NEW'
        row.prop(self, 'variant')
        if self.variant == 'SPOUT':
            from bl_packaging import spout
            for key in spout.PRIMARY:
                self.layout.prop(self, key.lower())
            self.layout.label(text='32 边形真实孔 / 管壁 / 内置法兰；未加盖，上口仍开')
            self.layout.label(text='末态几何验收；封合强度、气密和安装过程未校准')
            return
        if self.variant == 'ZIPPER':
            for key in ('pouch_width', 'pouch_height', 'seal_width', 'layout_gap', 'rail_scale', 'zip_margin', 'end_taper'):
                self.layout.prop(self, key)
            self.layout.label(text='明确 T/C 型材与安装翼；未校准压合力、保持力和气密')
            return
        if self.variant == 'TUBE':
            self.layout.prop(self, 'pouch_width', text='整张膜外裁切宽（mm）')
            for key in ('pouch_height', 'lap_width', 'seal_width', 'layout_gap'):
                self.layout.prop(self, key)
            _draw_text(self.layout, '一张膜，搭接纵封是外面对内面；底封是内面对内面，不能套用三边封拓扑。')
            _draw_text(self.layout, '顶部开口、固定未校准外观；底封过渡存在几何变形，不表示强度或容量。')
            return
        for key in ('pouch_width', 'pouch_height', 'gusset_width', 'seal_width', 'layout_gap'):
            self.layout.prop(self, key)
        if self.variant == 'ARC':
            self.layout.prop(self, 'arc_rise')
            self.layout.label(text='独立弧封底膜；16 段弦线，封宽沿参考纵坐标')
        _draw_text(self.layout, '参考膜片保持平面；底端多层焊区逐层配对，顶部开口。')
        _draw_text(self.layout, '褶底含外面对外面封合，双面可封材料尚未验证。外观不是容量或制造校准。')

    def execute(self, context):
        from bl_packaging import softbag, tube
        try:
            from bl_packaging import arc_bottom, spout, zipper
            primary = spout.PRIMARY if self.variant == 'SPOUT' else zipper.PRIMARY if self.variant == 'ZIPPER' else tube.PRIMARY if self.variant == 'TUBE' else arc_bottom.PRIMARY if self.variant == 'ARC' else softbag.PRIMARY
            changes = {k: getattr(self, k.lower()) for k in primary
                       if self.action == 'NEW' or self.properties.is_property_set(k.lower())}
            if self.action == 'NEW':
                _adapter().create(context, tube.TEMPLATE if self.variant == 'TUBE' else getattr(softbag, self.variant), changes)
                _frame_planar(context)
            else:
                root = _adapter().root_for(context)
                if root is None:
                    raise ValueError('请选择多膜片软包文档')
                doc = _adapter().load(root)
                if not (softbag.selected(doc) or tube.selected(doc)) or self.document_id and self.document_id != doc.object_id:
                    raise ValueError('活动软包文档已改变，请重新打开尺寸窗口')
                _adapter().recalculate(context, root, changes)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_zipper_state(Operator):
    """指定唇部让位后分离的几何预览；不是弹性接触求解"""
    bl_idname = 'packaging.zipper_state'
    bl_label = '单轨拉链 · 几何启闭'
    progress: FloatProperty(name='开启量', default=0, min=0, max=1)

    def invoke(self, context, _event):
        from bl_packaging import zipper
        root = _adapter().root_for(context)
        if root is None or not zipper.selected(_adapter().load(root)):
            return {'CANCELLED'}
        self.progress = zipper.config(_adapter().load(root))['progress']
        return context.window_manager.invoke_props_dialog(self, width=500)

    def draw(self, _context):
        self.layout.prop(self, 'progress', slider=True)
        self.layout.label(text='先让唇，再分离；不是压合力或气密验证')

    def execute(self, context):
        from bl_packaging import zipper
        try:
            root = _adapter().root_for(context)
            if root is None or not zipper.selected(_adapter().load(root)):
                raise ValueError('请选择单轨拉链袋')
            zipper.set_progress(root, self.progress)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_roll_top(Operator):
    """三边封的卷口铁丝封附加特征；未校准外观，不表示密封或保持力"""

    bl_idname = 'packaging.roll_top'
    bl_label = '卷口铁丝封 · 外观配置'
    action: EnumProperty(items=(('NEW', '新建三边封并添加', ''), ('EDIT', '编辑', ''),
                                ('REMOVE', '移除', '')), default='EDIT', options={'HIDDEN'})
    zone_height_mm: FloatProperty(name='预留卷边高度 mm', default=36, min=.01, max=1000)
    core_radius_mm: FloatProperty(name='芯部半径 mm', default=2, min=.01, max=100)
    radial_pitch_mm: FloatProperty(name='每圈显示间距 mm（不是膜厚）', default=1, min=.01, max=100)
    turns: FloatProperty(name='目标卷数', default=1, min=.01, max=3)
    wire_offset_mm: FloatProperty(name='铁丝距顶切边 mm', default=8, min=.01, max=1000)
    wire_width_mm: FloatProperty(name='扁条宽 mm', default=3, min=.01, max=100)
    wire_thickness_mm: FloatProperty(name='扁条厚 mm', default=.3, min=.001, max=10)
    end_extension_mm: FloatProperty(name='两端各伸出 mm', default=15, min=.01, max=1000)
    end_bend_radius_mm: FloatProperty(name='端部折回半径 mm', default=2, min=.01, max=100)
    progress: FloatProperty(name='收口及卷起量', default=1, min=0, max=1)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def invoke(self, context, _event):
        from bl_packaging import roll_top
        if self.action == 'REMOVE':
            return self.execute(context)
        if self.action == 'EDIT':
            root = _adapter().root_for(context)
            if root is None:
                self.report({'ERROR'}, '请先选择三边封包装文档')
                return {'CANCELLED'}
            try:
                c = roll_top.configuration(_adapter().load(root)) or roll_top.DEFAULTS
                for key, value in c.items():
                    setattr(self, key, value)
            except ValueError as error:
                self.report({'ERROR'}, str(error))
                return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self, width=440)

    def draw(self, _context):
        from bl_packaging import roll_top
        for key in roll_top.DEFAULTS:
            self.layout.prop(self, key)
        self.layout.label(text='先收拢袋口，再卷起；原膜片、封带和 UV 不变')
        self.layout.label(text='仅外观；不表示气密、封合强度或铁丝保持力')

    def execute(self, context):
        from bl_packaging import preview, roll_top, templates
        root, created = None, False
        try:
            if self.action == 'NEW':
                root, _doc = _adapter().create(context, templates.POUCH, make_preview=False)
                created = True
            else:
                root = _adapter().root_for(context)
            if root is None:
                raise ValueError('请选择三边封包装文档')
            roll_top.set_configuration(root, {k: getattr(self, k) for k in roll_top.DEFAULTS},
                                       enabled=self.action != 'REMOVE')
            root[preview.ENABLED] = True
            _frame_planar(context)
            return {'FINISHED'}
        except (ValueError, RuntimeError) as error:
            if created:
                oid = root.get(_adapter().OBJECT_ID_KEY)
                import bpy
                for obj in list(context.scene.objects):
                    if obj.get(_adapter().OBJECT_ID_KEY) == oid:
                        data = obj.data
                        bpy.data.objects.remove(obj, do_unlink=True)
                        if data and data.users == 0:
                            (bpy.data.meshes if isinstance(data, bpy.types.Mesh) else bpy.data.curves).remove(data)
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}


class PACKAGING_OT_softbag_condition(Operator):
    """仅更换未校准的外观工况；不指定气压、气量、灌装量或物理膜材"""
    bl_idname = 'packaging.softbag_condition'
    bl_label = '软包外观工况（未校准）'
    bl_options = {'REGISTER'}

    condition: EnumProperty(name='外观工况', items=(
        ('SEALED', '固定封合外观', ''), ('INFLATED_APPEARANCE', '充气外观 · 未校准', ''),
        ('VACUUM_APPEARANCE', '抽空外观 / 工况皱纹 · 未校准', '')), default='SEALED')
    amount: FloatProperty(name='外观幅度（非气压 / 气量）', default=.5, min=0., max=1.)
    document_id: StringProperty(options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        from bl_packaging import softbag
        value = _sidebar_document(context)
        return value is not None and softbag.is_film(value[1])

    def invoke(self, context, _event):
        from bl_packaging import softbag
        root, doc = _sidebar_document(context)
        cfg = softbag.configuration(doc)
        self.condition, self.amount = cfg['condition'], cfg['amount']
        self.document_id = doc.object_id
        return context.window_manager.invoke_props_dialog(self, width=650)

    def draw(self, _context):
        self.layout.prop(self, 'condition')
        row = self.layout.row()
        row.enabled = self.condition != 'SEALED'
        row.prop(self, 'amount', slider=True)
        _draw_text(self.layout, '改变派生网格；参考膜片、封带、设计褶和源 UV 保留。')
        _draw_text(self.layout, '顶部仍开口：这不是密闭气体或真空求解。无容量、封合强度或材料校准。')

    def execute(self, context):
        from bl_packaging import softbag
        try:
            root = _adapter().root_for(context)
            if root is None or self.document_id and _adapter().load(root).object_id != self.document_id:
                raise ValueError('活动软包文档已改变，请重新打开外观窗口')
            softbag.set_condition(root, self.condition, 0. if self.condition == 'SEALED' else self.amount)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


def _carton_config_poll(context):
    from bl_packaging import templates
    root = _adapter().root_for(context)
    try:
        return context.mode == 'OBJECT' and root is not None and _adapter().load(root).template_id in templates.CARTON_TEMPLATES
    except ValueError:
        return False


def _config_document(context, document_id=''):
    if not _carton_config_poll(context):
        raise ValueError('请先选择插口盒文档')
    root = _adapter().root_for(context)
    document = _adapter().load(root)
    if document_id and document.object_id != document_id:
        raise ValueError('活动包装文档已变更，请重新打开配置窗口')
    return root, document


def _config_changed(operator, name):
    loaded = getattr(operator, '_loaded_values', None)
    return (getattr(operator, name) != loaded[name] if loaded is not None else
            operator.properties.is_property_set(name))


class PACKAGING_OT_material_config(Operator):
    """保存材料卡；公称纸厚通过现有命名草图尺寸重算，未知测量值留空"""

    bl_idname = 'packaging.material_config'
    bl_label = '材料与纸厚配置（mm）'
    document_id: StringProperty(options={'HIDDEN'})
    material_id: StringProperty(name='材料编号', default='MATERIAL_DEFAULT')
    name: StringProperty(name='材料名称', default='未指定材料')
    structure: EnumProperty(name='结构', items=(
        ('UNSPECIFIED', '未指定', ''), ('PAPER', '纸张', ''), ('SOLID_PAPERBOARD', '实心纸板', ''),
        ('CORRUGATED', '瓦楞纸板', ''), ('LAMINATE', '复合材料', '尚无各层力学求解')))
    surface_grade: StringProperty(name='纸种 / 表层（如牛皮纸）')
    thickness_mm: FloatProperty(name='公称纸厚', min=.001, default=.4, precision=4)
    use_compressed: BoolProperty(name='已知压后厚度')
    compressed_caliper_mm: FloatProperty(name='压后厚度', min=.001, default=.2, precision=4)
    use_grammage: BoolProperty(name='已知定量')
    grammage_g_m2: FloatProperty(name='定量 g/m²', min=.001, default=300., precision=2)
    flute_code: StringProperty(name='楞型（供应商编号）')
    use_flute: BoolProperty(name='已知楞向')
    flute_angle: FloatProperty(name='楞向角（度，刀模 XY）', default=90., min=-180., max=180., precision=2)
    measurement_ref: StringProperty(name='材料测量 / 来源记录')

    @classmethod
    def poll(cls, context):
        return _carton_config_poll(context)

    def invoke(self, context, _event):
        from bl_packaging import manufacturing
        _root, doc = _config_document(context)
        self.document_id = doc.object_id
        card = manufacturing.material(doc)
        for key in ('material_id', 'name', 'structure', 'surface_grade', 'flute_code', 'measurement_ref'):
            setattr(self, key, card[key])
        self.thickness_mm = card['caliper_mm']
        for toggle, field in (('use_compressed', 'compressed_caliper_mm'), ('use_grammage', 'grammage_g_m2')):
            setattr(self, toggle, card[field] is not None)
            if card[field] is not None:
                setattr(self, field, card[field])
        self.use_flute = card['flute_direction'] is not None
        if self.use_flute:
            self.flute_angle = math.degrees(math.atan2(*reversed(card['flute_direction'])))
        self._loaded_values = {key: getattr(self, key) for key in self.__annotations__ if key != 'document_id'}
        return context.window_manager.invoke_props_dialog(self, width=650)

    def draw(self, _context):
        layout = self.layout
        for name in ('material_id', 'name', 'structure', 'surface_grade', 'thickness_mm'):
            layout.prop(self, name)
        for toggle, name in (('use_compressed', 'compressed_caliper_mm'), ('use_grammage', 'grammage_g_m2')):
            row = layout.row()
            row.prop(self, toggle)
            if getattr(self, toggle):
                row.prop(self, name)
        if self.structure == 'CORRUGATED':
            layout.prop(self, 'flute_code')
            layout.prop(self, 'use_flute')
            if self.use_flute:
                layout.prop(self, 'flute_angle')
        layout.prop(self, 'measurement_ref')
        _draw_text(layout, '纸纹沿盒高；牛皮纸是纸种，瓦楞是结构。未知值不自动查表。')
        _draw_text(layout, '压后厚度只供对应转轴近似使用，面板实体仍用公称厚度；尚无材料本构。')

    def execute(self, context):
        try:
            root, doc = _config_document(context, self.document_id)
            changes = {key: getattr(self, key) for key in
                       ('material_id', 'name', 'structure', 'surface_grade', 'measurement_ref', 'flute_code')
                       if _config_changed(self, key)}
            for toggle, name in (('use_compressed', 'compressed_caliper_mm'), ('use_grammage', 'grammage_g_m2')):
                if _config_changed(self, toggle) or _config_changed(self, name):
                    changes[name] = getattr(self, name) if getattr(self, toggle) else None
            if _config_changed(self, 'use_flute') or _config_changed(self, 'flute_angle'):
                angle = math.radians(self.flute_angle)
                changes['flute_direction'] = [math.cos(angle), math.sin(angle)] if self.use_flute else None
            if changes.get('structure', doc.extensions.get('material_layers', {}).get('structure')
                           if doc.extensions.get('material_layers') else 'UNSPECIFIED') != 'CORRUGATED':
                changes.update(flute_code='', flute_direction=None)
            _adapter().configure_manufacturing(
                context, root, material_changes=changes,
                thickness_mm=self.thickness_mm if _config_changed(self, 'thickness_mm') else None)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        self.report({'INFO'}, '材料配置已保存；厚度与引用已检查')
        return {'FINISHED'}


_CREASE_TARGETS = (('ALL', '默认工艺（保留单条覆盖）', ''),) + tuple(
    ('HINGE_'+key, label, '') for key, label in (
        ('FRONT_RIGHT', '主面 → 右侧壁'), ('RIGHT_BACK', '右侧壁 → 背面'), ('BACK_LEFT', '背面 → 左侧壁'),
        ('GLUE_ROOT', '主面 → 糊口翼'), ('DUST_TOP_LEFT', '左上防尘翼'), ('DUST_TOP_RIGHT', '右上防尘翼'),
        ('DUST_BOTTOM_LEFT', '左下防尘翼'), ('DUST_BOTTOM_RIGHT', '右下防尘翼'),
        ('LID_TOP', '上盖翼'), ('LID_BOTTOM', '下盖翼'), ('TUCK_TOP', '上插舌'), ('TUCK_BOTTOM', '下插舌')))
_PROCESS_OPTIONALS = (
    ('tool_width_mm', '压线刀宽'), ('channel_width_mm', '底模槽宽'), ('channel_depth_mm', '底模槽深'),
    ('bend_zone_width_mm', '弯曲区宽（未建模）'), ('inside_loss_mm', '内损（记录）'), ('outside_gain_mm', '外增（记录）'))


def _load_crease(operator, context):
    from bl_packaging import manufacturing
    _root, doc = _config_document(context, operator.document_id)
    operator.document_id = doc.object_id
    spec = doc.extensions.get('manufacturing_spec') or manufacturing.process_catalog_defaults()
    if operator.target == 'ALL':
        key = spec['default_crease_profile']
        value = spec['crease_profiles'][key] if key is not None else manufacturing.process_defaults()
    else:
        value = manufacturing.profile(doc, doc.joints[operator.target])
    for key in ('name', 'design_kind', 'tool_kind', 'processing_side', 'axis_mode', 'measurement_ref'):
        setattr(operator, key, value[key])
    operator.pass_count = str(value['processing_pass_count']) if value['processing_pass_count'] else 'UNKNOWN'
    for name in ('design_spacing_mm', 'pass_spacing_mm', 'axis_offset_mm'):
        if value[name] is not None:
            setattr(operator, name, value[name])
    for name, _label in _PROCESS_OPTIONALS:
        setattr(operator, 'use_'+name, value[name] is not None)
        if value[name] is not None:
            setattr(operator, name, value[name])
    operator.contact_gap_mm = spec['nominal_contact_gap_mm']
    operator.confirm_measurement = False
    operator.inherit = False
    operator._loaded_values = {key: getattr(operator, key) for key in operator.__annotations__
                               if key not in {'document_id', 'target', 'advanced'}}


def _crease_target_changed(operator, context):
    if getattr(operator, '_loaded_values', None) is not None:
        _load_crease(operator, context)


class PACKAGING_OT_crease_config(Operator):
    """逐条配置压痕；双道加工不增加设计铰链，未支持的工艺保留配置并暂停厚度预览"""

    bl_idname = 'packaging.crease_config'
    bl_label = '压痕工艺与转轴配置（mm）'
    document_id: StringProperty(options={'HIDDEN'})
    target: EnumProperty(name='作用铰链', items=_CREASE_TARGETS, update=_crease_target_changed)
    inherit: BoolProperty(name='移除此条覆盖，继承默认工艺')
    name: StringProperty(name='工艺名称', default='未指定压痕工艺')
    design_kind: EnumProperty(name='设计折线', items=(
        ('SINGLE_CREASE', '单设计折线', ''), ('DOUBLE_CREASE', '双设计折线（几何待实现）', '不冒充单铰链')))
    design_spacing_mm: FloatProperty(name='双设计折线间距', min=.001, default=1., precision=4)
    tool_kind: EnumProperty(name='工艺', items=(
        ('UNSPECIFIED', '未指定', ''), ('STANDARD_CREASE', '普通压痕', ''), ('REVERSE_CREASE', '反压（几何待实现）', ''),
        ('HALF_CUT', '半切（几何待实现）', ''), ('V_GROOVE', 'V 槽（几何待实现）', '')))
    pass_count: EnumProperty(name='加工道数', items=(
        ('UNKNOWN', '未知', ''), ('1', '单道加工', ''), ('2', '双道加工', '加工轨迹不等于两条设计折线')))
    pass_spacing_mm: FloatProperty(name='双道加工中心距', min=.001, default=1., precision=4)
    processing_side: EnumProperty(name='加工侧', items=(('OUTER', '外表面', ''), ('INNER', '内表面', '')))
    axis_mode: EnumProperty(name='转轴近似', items=(
        ('MID_CALIPER', '公称纸厚的一半', ''), ('COMPRESSED_MID', '记录压后厚度的一半', ''),
        ('EXPLICIT', '指定内偏距离', '从刀模外参考面朝 INNER 的距离')))
    axis_offset_mm: FloatProperty(name='轴向内偏', min=0., default=.2, precision=4)
    contact_gap_mm: FloatProperty(name='全局接触目标间隙（仅检查）', min=0., default=0., precision=4)
    advanced: BoolProperty(name='工具尺寸、内损外增与测量记录')
    measurement_ref: StringProperty(name='本工艺测量记录')
    confirm_measurement: BoolProperty(name='将此测量记录关联当前材料与工艺（不代表力学校准）')
    for _key, _label in _PROCESS_OPTIONALS:
        __annotations__['use_'+_key] = BoolProperty(name='已知'+_label)
        __annotations__[_key] = FloatProperty(
            name=_label, min=0. if _key in {'inside_loss_mm', 'outside_gain_mm'} else .0001, default=1., precision=4)

    @classmethod
    def poll(cls, context):
        return _carton_config_poll(context)

    def invoke(self, context, _event):
        _load_crease(self, context)
        return context.window_manager.invoke_props_dialog(self, width=720)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, 'target')
        if self.target != 'ALL':
            layout.prop(self, 'inherit')
            if self.inherit:
                return
        for key in ('name', 'design_kind'):
            layout.prop(self, key)
        if self.design_kind == 'DOUBLE_CREASE':
            layout.prop(self, 'design_spacing_mm')
        layout.prop(self, 'tool_kind')
        row = layout.row()
        row.prop(self, 'pass_count')
        if self.pass_count == '2':
            row.prop(self, 'pass_spacing_mm')
        layout.prop(self, 'processing_side')
        layout.prop(self, 'axis_mode')
        if self.axis_mode == 'EXPLICIT':
            layout.prop(self, 'axis_offset_mm')
        layout.prop(self, 'advanced')
        if self.advanced:
            for key, _label in _PROCESS_OPTIONALS:
                row = layout.row()
                row.prop(self, 'use_'+key)
                if getattr(self, 'use_'+key):
                    row.prop(self, key)
            for key in ('contact_gap_mm', 'measurement_ref', 'confirm_measurement'):
                layout.prop(self, key)
        _draw_text(layout, '双道加工只记录轨迹；双设计折线、反压、半切和 V 槽尚无厚度几何。')
        _draw_text(layout, '轴位参与刚片折起。工具槽宽不等于弯曲区宽；内损外增尚未补偿刀模。')

    def execute(self, context):
        from bl_packaging import manufacturing, preview
        try:
            root, doc = _config_document(context, self.document_id)
            if self.inherit:
                _adapter().configure_manufacturing(context, root, target=self.target, inherit=True)
            else:
                spec = doc.extensions.get('manufacturing_spec') or manufacturing.process_catalog_defaults()
                current = (spec['crease_profiles'].get(spec['default_crease_profile'], manufacturing.process_defaults())
                           if self.target == 'ALL' else manufacturing.profile(doc, doc.joints[self.target]))
                changes = {key: getattr(self, key) for key in
                           ('name', 'design_kind', 'tool_kind', 'processing_side', 'axis_mode')
                           if _config_changed(self, key)}
                if _config_changed(self, 'pass_count'):
                    changes['processing_pass_count'] = None if self.pass_count == 'UNKNOWN' else int(self.pass_count)
                for field, kind, enabled in (('design_spacing_mm', 'design_kind', 'DOUBLE_CREASE'),
                                              ('pass_spacing_mm', 'processing_pass_count', 2),
                                              ('axis_offset_mm', 'axis_mode', 'EXPLICIT')):
                    control = 'pass_count' if kind == 'processing_pass_count' else kind
                    if _config_changed(self, control) or _config_changed(self, field):
                        changes[field] = getattr(self, field) if changes.get(kind, current[kind]) == enabled else None
                for key, _label in _PROCESS_OPTIONALS:
                    if _config_changed(self, 'use_'+key) or _config_changed(self, key):
                        changes[key] = getattr(self, key) if getattr(self, 'use_'+key) else None
                if _config_changed(self, 'measurement_ref') or self.confirm_measurement:
                    changes['measurement_ref'] = self.measurement_ref
                _adapter().configure_manufacturing(
                    context, root, process_changes=changes, target=self.target,
                    contact_gap_mm=self.contact_gap_mm if _config_changed(self, 'contact_gap_mm') else None)
            message = '配置已保存；'+('厚度预览未更新：工艺几何尚未实现' if root.get(preview.ERROR) else '预览已重算')
            self.report({'WARNING'} if root.get(preview.ERROR) else {'INFO'}, message)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_check_planar(Operator):
    """检查平面结构、封合面侧和草图 UID；失效引用会阻止重算与导出"""

    bl_idname = "packaging.check_planar"
    bl_label = "包装二维结构与引用检查"

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def invoke(self, context, _event):
        try:
            self._document = _adapter().check(_adapter().root_for(context))
        except ValueError as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self, width=740)

    def draw(self, _context):
        document = self._document
        layout = self.layout
        _draw_text(layout, "v0.1 · mm · {:d} 个区域 / {:d} 条边界 / {:d} 个连接".format(
            len(document.regions), len(document.boundaries), len(document.joints)))
        if not document.diagnostics:
            layout.label(text="二维结构和引用检查通过", icon='CHECKMARK')
        for issue in document.diagnostics:
            _draw_section(layout, issue.severity + ' · ' + issue.code,
                          issue.message + ('\n' + ', '.join(issue.roles) if issue.roles else ''))

    def execute(self, context):
        try:
            document = _adapter().check(_adapter().root_for(context))
            failures = [issue for issue in document.diagnostics if issue.severity == 'ERROR']
            if failures:
                self.report({'ERROR'}, '; '.join(issue.code for issue in failures))
                return {'CANCELLED'}
            self.report({'INFO'}, "二维结构与草图引用检查通过")
        except ValueError as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_export_planar(Operator, ExportHelper):
    """导出单位 mm 的 CUT / CREASE 图层和原始平面 UV；引用失效时拒绝导出"""

    bl_idname = "packaging.export_planar"
    bl_label = "导出包装平面 SVG"
    filename_ext = ".svg"
    filter_glob: StringProperty(default="*.svg", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        try:
            _adapter().export(_adapter().root_for(context), bpy.path.abspath(self.filepath))
        except (ValueError, OSError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_export_document(Operator, ExportHelper):
    """导出六对象 v0.1 JSON；包装文档也随 .blend 保存，无需扩展 DNA"""

    bl_idname = "packaging.export_document"
    bl_label = "导出包装文档 JSON"
    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        try:
            document = _adapter().check(_adapter().root_for(context))
            document.save(bpy.path.abspath(self.filepath))
        except (ValueError, OSError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_export_artwork(Operator, ExportHelper):
    """导出带空白 ARTWORK 层的毫米对位页；绘制印刷内容后隐藏辅助层并整页输出图片"""

    bl_idname = 'packaging.export_artwork'
    bl_label = '导出印刷对位模板 SVG'
    filename_ext = '.svg'
    filter_glob: StringProperty(default='*.svg', options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        try:
            _adapter().export_artwork(_adapter().root_for(context), bpy.path.abspath(self.filepath))
        except (ValueError, RuntimeError, OSError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_load_artwork(Operator, ImportHelper):
    """载入按模板整页输出的印刷图片并随 blend 打包；SVG 需先隐藏辅助层后光栅化"""

    bl_idname = 'packaging.load_artwork'
    bl_label = '载入印刷稿 PNG / TIFF'
    filter_glob: StringProperty(default='*.png;*.tif;*.tiff;*.jpg;*.jpeg', options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        from bl_packaging import artwork, preview
        try:
            artwork.load(_adapter().root_for(context), self.filepath)
            preview.redraw()
        except (ValueError, RuntimeError, OSError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_clear_artwork(Operator):
    """移除预览的印刷稿，恢复结构配色；保留原始毫米 UV"""

    bl_idname = 'packaging.clear_artwork'
    bl_label = '清除印刷稿'

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        from bl_packaging import artwork, preview
        try:
            artwork.clear(_adapter().root_for(context))
            preview.redraw()
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_structural_dimensions(Operator):
    """独立结构的命名尺寸；派生尺寸由现有草图约束求解"""
    bl_idname = 'packaging.structural_dimensions'
    bl_label = '结构尺寸与工艺'
    bl_options = {'REGISTER'}

    action: EnumProperty(items=(('NEW', '新建', ''), ('EDIT', '编辑', '')), default='NEW')
    structure: EnumProperty(name='结构', items=(('SLEEVE','套盒',''),('TRAY','四角糊合托盘',''),
                                               ('DRAWER','抽屉盒（套筒＋托盘）',''),
                                               ('MAILER','连体盖卷折壁邮寄盒','')), default='SLEEVE')
    item_width: FloatProperty(name='内件宽 X (mm)', default=80, min=1)
    item_height: FloatProperty(name='内件高 Z (mm)', default=50, min=1)
    item_length: FloatProperty(name='内件轴向长 Y (mm)', default=110, min=1)
    slide_clearance: FloatProperty(name='每侧可用滑配净空 (mm)', default=.6, min=.01)
    axial_length: FloatProperty(name='套筒实际轴向切长 (mm)', default=120, min=1)
    thickness: FloatProperty(name='实心纸板厚度 (mm)', default=.4, min=.01)
    compressed_caliper: FloatProperty(name='压后厚度 (mm)', default=.2, min=.01)
    bend_width: FloatProperty(name='有限压痕宽 (mm)', default=1, min=.01)
    glue_width: FloatProperty(name='内糊口宽 (mm)', default=12, min=1)
    glue_bevel: FloatProperty(name='糊口端让位 (mm)', default=4, min=.1)
    fit_clearance: FloatProperty(name='层间 / 槽口净空 (mm)', default=.3, min=.05)
    ear_width: FloatProperty(name='盖耳宽 (mm)', default=20, min=1)
    ear_depth: FloatProperty(name='盖耳深 (mm)', default=12, min=1)
    dust_depth: FloatProperty(name='端壁夹持襟片深 (mm)', default=12, min=1)
    skirt_depth: FloatProperty(name='外前裙深 (mm)', default=12, min=1)
    bevel: FloatProperty(name='耳端斜角 (mm)', default=3, min=.1)

    def invoke(self, context, _event):
        if self.action=='NEW' and self.structure=='MAILER':
            from bl_packaging import mailer
            for key,value,_unit in mailer.PRIMARY:
                prop={'OUTER_WIDTH':'item_width','OUTER_LENGTH':'item_length','OUTER_HEIGHT':'item_height'}.get(key,key.lower())
                if not self.properties.is_property_set(prop):
                    setattr(self,prop,value)
        if self.action == 'EDIT':
            try:
                doc = _adapter().load(_adapter().root_for(context))
                from bl_packaging import drawer, structures
                self.structure = ('DRAWER' if drawer.related(doc) else
                                  'MAILER' if doc.template_id==structures.MAILER else
                                  'TRAY' if doc.template_id == structures.TRAY else 'SLEEVE')
                if self.structure == 'DRAWER':
                    parts=drawer.roots(doc)
                    sleeve=_adapter().load(parts['SLEEVE'])
                    self.slide_clearance=sleeve.parameters['SLIDE_CLEARANCE'].value
                    self.axial_length=sleeve.parameters['AXIAL_LENGTH'].value
                    doc=_adapter().load(parts['TRAY'])
                for key, parameter in doc.parameters.items():
                    if not parameter.expression and hasattr(self, key.lower()):
                        setattr(self, key.lower(), parameter.value)
                if doc.template_id in (structures.TRAY,structures.MAILER):
                    for a,b in (('item_width','OUTER_WIDTH'),('item_length','OUTER_LENGTH'),('item_height','OUTER_HEIGHT')):
                        setattr(self,a,doc.parameters[b].value)
            except ValueError as error:
                self.report({'ERROR'}, str(error))
                return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self, width=520)

    def draw(self, _context):
        row=self.layout.row()
        row.enabled=self.action!='EDIT'
        row.prop(self,'structure')
        if self.structure=='MAILER':
            for key in ('item_width','item_length','item_height'):
                self.layout.prop(self,key,text={'item_width':'闭合外宽 W (mm)',
                    'item_length':'含前裙外长 L (mm)','item_height':'闭合外高 H (mm)'}[key])
            for key in ('thickness','compressed_caliper','bend_width','fit_clearance','ear_width',
                        'ear_depth','dust_depth','skirt_depth','bevel'):
                self.layout.prop(self,key)
            self.layout.label(text='实心纸板；插接 / 夹持几何；瓦楞与保持力未校准')
            return
        for key in ('item_width', 'item_height', 'item_length', 'slide_clearance', 'axial_length',
                    'thickness', 'compressed_caliper', 'bend_width', 'glue_width', 'glue_bevel'):
            if self.structure!='SLEEVE' and key in ('glue_width','glue_bevel'):
                continue
            if self.structure=='TRAY' and key in ('axial_length','slide_clearance'):
                continue
            labels={'item_width':'托盘外宽 X (mm)','item_height':'托盘外高 Z (mm)',
                    'item_length':'托盘外长 Y (mm)'} if self.structure!='SLEEVE' else {}
            self.layout.prop(self, key,**({'text':labels[key]} if key in labels else {}))
        self.layout.label(text='糊口 OUTER → 侧壁 INNER；零胶层，未经材料校准')
        self.layout.label(text='糊口占用单独计厚；抽拉与折起相互独立')

    def execute(self, context):
        from bl_packaging import drawer, structures
        values = {key.upper(): getattr(self, key) for key in (
            'item_width', 'item_height', 'item_length', 'slide_clearance', 'axial_length',
            'thickness', 'compressed_caliper', 'bend_width', 'glue_width', 'glue_bevel')}
        try:
            if self.structure=='MAILER':
                from bl_packaging import mailer
                dims={'OUTER_WIDTH':self.item_width,'OUTER_LENGTH':self.item_length,'OUTER_HEIGHT':self.item_height}
                dims.update({key:getattr(self,key.lower()) for key,_v,_u in mailer.PRIMARY if key not in dims})
                if self.action=='NEW':
                    _adapter().create(context,structures.MAILER,dims)
                else:
                    root=_adapter().root_for(context)
                    if _adapter().load(root).template_id!=structures.MAILER:
                        raise ValueError('STRUCTURAL_TEMPLATE_MISMATCH')
                    _adapter().recalculate(context,root,dims)
                return {'FINISHED'}
            if self.structure in ('TRAY','DRAWER'):
                tray_values={a:values[b] for a,b in (('OUTER_WIDTH','ITEM_WIDTH'),('OUTER_LENGTH','ITEM_LENGTH'),
                    ('OUTER_HEIGHT','ITEM_HEIGHT'),('THICKNESS','THICKNESS'),
                    ('COMPRESSED_CALIPER','COMPRESSED_CALIPER'),('BEND_WIDTH','BEND_WIDTH'))}
                if self.action=='NEW':
                    if self.structure=='DRAWER':
                        drawer.create(context,tray_parameters=tray_values,clearance=self.slide_clearance,sleeve_length=self.axial_length)
                    else:
                        _adapter().create(context,structures.TRAY,tray_values)
                elif self.structure=='DRAWER':
                    drawer.recalculate_pair(context,_adapter().root_for(context),tray_parameters=tray_values,
                                            clearance=self.slide_clearance,sleeve_length=self.axial_length)
                else:
                    _adapter().recalculate(context,_adapter().root_for(context),tray_values)
                return {'FINISHED'}
            if self.action == 'NEW':
                _adapter().create(context, structures.SLEEVE, values)
            else:
                root = _adapter().root_for(context)
                if _adapter().load(root).template_id != structures.SLEEVE:
                    raise ValueError('STRUCTURAL_TEMPLATE_MISMATCH')
                _adapter().recalculate(context, root, values)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_connection_dimensions(Operator):
    """独立钉合 / T 形插锁试件；不能替代任意纸盒连接或保持力标定"""
    bl_idname = 'packaging.connection_dimensions'
    bl_label = '4D 连接试件 · 尺寸'
    bl_options = {'REGISTER', 'UNDO'}

    action: EnumProperty(items=(('NEW', '新建', ''), ('EDIT', '编辑', '')), default='NEW')
    kind: EnumProperty(name='结构 / 试件', items=(('STAPLE', '预冲孔钉合试件', ''), ('LOCK', '折耳 T 形插锁试件', ''),
        ('TRAY_STAPLE', '四角钉合开口托盘', ''), ('TRAY_LOCK', '四角挡帽折耳锁销托盘', '')))
    outer_width: FloatProperty(name='托盘外宽 mm', default=80, min=.001)
    outer_length: FloatProperty(name='托盘外长 mm', default=110, min=.001)
    outer_height: FloatProperty(name='托盘外高 mm', default=50, min=.001)
    compressed_caliper: FloatProperty(name='压后厚度 mm', default=.2, min=.001)
    bend_width: FloatProperty(name='弯曲区宽 mm', default=1, min=.001)
    tab_depth: FloatProperty(name='搭接襟片深 mm', default=12, min=.001)
    tab_bevel: FloatProperty(name='襟片倒角 mm', default=3, min=.001)
    cap_width: FloatProperty(name='挡帽沿盒高宽 mm', default=14, min=.001)
    cap_depth: FloatProperty(name='挡帽沿侧壁深 mm', default=8, min=.001)
    pin_head_depth: FloatProperty(name='锁销肩深 mm', default=3, min=.001)
    coupon_width: FloatProperty(name='纸片宽 mm', default=60, min=.001)
    coupon_height: FloatProperty(name='纸片高 mm', default=40, min=.001)
    thickness: FloatProperty(name='纸厚 mm', default=.4, min=.001)
    overlap: FloatProperty(name='搭接宽 mm', default=16, min=.001)
    staple_pitch: FloatProperty(name='钉腿间距 mm', default=12, min=.001)
    wire_size: FloatProperty(name='方钉丝边长 mm', default=.6, min=.001)
    hole_clearance: FloatProperty(name='钉孔每侧净空 mm', default=.05, min=.001)
    leg_length: FloatProperty(name='钉腿有效长度 mm', default=4.8, min=.001)
    neck_width: FloatProperty(name='锁颈宽 mm', default=8, min=.001)
    neck_height: FloatProperty(name='锁颈高 mm', default=18, min=.001)
    head_width: FloatProperty(name='T 头宽 mm', default=16, min=.001)
    head_depth: FloatProperty(name='T 头深 mm', default=6, min=.001)
    slot_length: FloatProperty(name='接收槽长 mm', default=10, min=.001)
    slot_width: FloatProperty(name='接收槽宽 mm', default=6, min=.001)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT'

    def _template(self):
        from bl_packaging import connections, mounted
        return {'STAPLE': connections.STAPLE, 'LOCK': connections.LOCK,
                'TRAY_STAPLE': mounted.STAPLE, 'TRAY_LOCK': mounted.LOCK}[self.kind]

    def invoke(self, context, _event):
        from bl_packaging import connections
        if self.action == 'EDIT':
            try:
                doc = _adapter().load(_adapter().root_for(context))
                if not connections.selected(doc):
                    raise ValueError('请选择 4D 独立连接试件')
                self.kind = next(k for k in ('STAPLE', 'LOCK', 'TRAY_STAPLE', 'TRAY_LOCK')
                                 if {'STAPLE': connections.STAPLE, 'LOCK': connections.LOCK,
                                     'TRAY_STAPLE': connections.mounted.STAPLE,
                                     'TRAY_LOCK': connections.mounted.LOCK}[k] == doc.template_id)
                for key in connections.DEFAULTS[doc.template_id]:
                    setattr(self, 'pin_head_depth' if self.kind == 'TRAY_LOCK' and key == 'HEAD_DEPTH' else key.lower(), doc.parameters[key].value)
            except (ValueError, RuntimeError) as error:
                self.report({'ERROR'}, str(error))
                return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self, width=460)

    def draw(self, _context):
        from bl_packaging import connections
        if self.action == 'NEW':
            self.layout.prop(self, 'kind')
        for key in connections.DEFAULTS[self._template()]:
            self.layout.prop(self, 'pin_head_depth' if self.kind == 'TRAY_LOCK' and key == 'HEAD_DEPTH' else key.lower())
        self.layout.label(text='具体托盘或独立试件；先核二维表，再验实体')
        self.layout.label(text='直角理想化；保持力、穿刺及压痕力学未校准')

    def execute(self, context):
        from bl_packaging import connections
        try:
            template = self._template()
            changes = {key: getattr(self, key.lower()) for key in connections.DEFAULTS[template]}
            if self.kind == 'TRAY_LOCK':
                changes['HEAD_DEPTH'] = self.pin_head_depth
            if self.action == 'NEW':
                _adapter().create(context, template, changes)
            else:
                root = _adapter().root_for(context)
                if root is None or _adapter().load(root).template_id != template:
                    raise ValueError('CONNECTION_TEMPLATE_MISMATCH')
                _adapter().recalculate(context, root, changes)
            _frame_planar(context)
        except (ValueError, RuntimeError, KeyError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_connection_check(Operator):
    """分别检查实体接触、法向拔出阻挡及支持范围内的装配路径"""
    bl_idname = 'packaging.connection_check'
    bl_label = '连接接触与保持条件'

    @classmethod
    def poll(cls, context):
        from bl_packaging import connections
        selected = _sidebar_document(context)
        return selected is not None and connections.selected(selected[1])

    def execute(self, context):
        import json
        from bl_packaging import connections, preview
        try:
            document = preview.valid_document(_adapter().root_for(context))
            state = connections.evaluate(document)
            path = connections.verify_path(document)
            if path.get('available') and not path['sampled_path_passed']:
                raise ValueError('CONNECTION_PATH_FAILED')
            print('PACKAGING_CONNECTION_REPORT', json.dumps(state['report'] | {'path': path}))
            self.report({'INFO'}, '实体穿透 0；接触与法向止退通过。保持力未校准；详见控制台报告')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}


class VIEW3D_MT_packaging_new_carton(Menu):
    bl_label = "新建纸盒"

    def draw(self, _context):
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        for template, label, feature in (
                ('CARTON', '直插口盒…', False),
                ('REVERSE_CARTON', '反插口盒…', False),
                ('CARTON', '直插口盒 · 易开上盖…', True)):
            props = layout.operator('packaging.planar_dimensions', text=label)
            props.action = 'NEW'
            props.template = template
            props.compensated = feature
            props.easy_open = feature
        layout.separator()
        for structure, label in (('SLEEVE', '套盒 · 两端开口…'),
                                 ('DRAWER', '抽屉盒 · 套筒与托盘…'),
                                 ('MAILER', '邮寄／飞机盒 · 实心纸板…')):
            props = layout.operator('packaging.structural_dimensions', text=label)
            props.action = 'NEW'
            props.structure = structure
        layout.separator()
        for kind, label in (('STAPLE', '4D 钉合 · 预冲孔试件…'), ('LOCK', '4D T 形折耳插锁 · 试件…')):
            props = layout.operator('packaging.connection_dimensions', text=label)
            props.action = 'NEW'
            props.kind = kind
        for kind, label in (('TRAY_STAPLE', '开口托盘 · 四角钉合…'), ('TRAY_LOCK', '开口托盘 · 四角挡帽折耳锁销…')):
            props = layout.operator('packaging.connection_dimensions', text=label)
            props.action = 'NEW'
            props.kind = kind


class VIEW3D_MT_packaging_new_pouch(Menu):
    bl_label = "新建软包"

    def draw(self, _context):
        self.layout.operator_context = 'INVOKE_DEFAULT'
        for variant, label in (('ZIPPER', '三边封袋 · 单轨 T/C 拉链…'),
                               ('SPOUT', '三边封袋 · 前膜开孔吸嘴（未加盖）…')):
            props = self.layout.operator('packaging.softbag_dimensions', text=label)
            props.action = 'NEW'
            props.variant = variant
        self.layout.operator('packaging.roll_top', text='三边封袋 · 卷口铁丝封…').action = 'NEW'
        props = self.layout.operator('packaging.softbag_dimensions', text='单膜筒状袋 · 搭接纵封…')
        props.action = 'NEW'
        props.variant = 'TUBE'
        props = self.layout.operator('packaging.planar_dimensions', text="三边封袋…")
        props.action = 'NEW'
        props.template = 'POUCH'
        props = self.layout.operator('packaging.softbag_dimensions', text='侧风琴褶袋 · 四膜片…')
        props.action = 'NEW'
        props.variant = 'SIDE'
        props = self.layout.operator('packaging.softbag_dimensions', text='底褶袋 · 独立底膜…')
        props.action = 'NEW'
        props.variant = 'BOTTOM'
        props = self.layout.operator('packaging.softbag_dimensions', text='自立外观袋 · 矩形独立底膜…')
        props.action = 'NEW'
        props.variant = 'STAND'
        props = self.layout.operator('packaging.softbag_dimensions', text='弧封底褶袋 · 独立底膜…')
        props.action = 'NEW'
        props.variant = 'ARC'


def _sidebar_document(context):
    if context.mode != 'OBJECT':
        return None
    root = _adapter().root_for(context)
    if root is None:
        return None
    try:
        return root, _adapter().load(root)
    except (ValueError, RuntimeError):
        return None


def _paper_sidebar_poll(context):
    from bl_packaging import connections, structures, templates
    selected = _sidebar_document(context)
    return selected is not None and not connections.selected(selected[1]) and (selected[1].template_id in templates.CARTON_TEMPLATES or
                                     structures.selected(selected[1]))


class VIEW3D_PT_packaging_planar(Panel):
    bl_label = "包装文档"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"

    @classmethod
    def register(cls):
        from bl_packaging import preview
        preview.register()

    @classmethod
    def unregister(cls):
        from bl_packaging import preview
        preview.unregister()

    def draw(self, context):
        layout = self.layout
        root = _adapter().root_for(context)
        if root is None:
            layout.label(text="从包装菜单新建或选择包装文档")
            return
        try:
            document = _adapter().load(root)
        except ValueError as error:
            _draw_text(layout, str(error), columns=36)
            return
        layout.label(text="v0.1 文档 · mm")
        layout.label(text="{:d} 区域 / {:d} 边界 / {:d} 连接".format(
            len(document.regions), len(document.boundaries), len(document.joints)))
        layout.label(text="平面来源：DIELINE_MM")
        from bl_packaging import preview
        if root.get(preview.ERROR):
            _draw_section(layout, "预览未更新", root[preview.ERROR], columns=36)


class VIEW3D_PT_packaging_structure(Panel):
    bl_label = "结构"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"
    bl_parent_id = 'VIEW3D_PT_packaging_planar'

    @classmethod
    def poll(cls, context):
        return _sidebar_document(context) is not None

    def draw(self, context):
        from bl_packaging import connections, preview, softbag, structures, templates, tube
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        root, document = _sidebar_document(context)
        edit = ('packaging.connection_dimensions' if connections.selected(document) else
                'packaging.softbag_dimensions' if softbag.selected(document) or tube.selected(document) else
                'packaging.structural_dimensions' if structures.selected(document) else 'packaging.planar_dimensions')
        layout.operator(edit, text="编辑尺寸并重算…").action = 'EDIT'
        layout.operator('packaging.check_planar', text="检查引用…")
        layout.operator('packaging.preview_update', text="更新预览")
        if connections.selected(document):
            layout.label(text=connections.LABELS[document.template_id])
            layout.operator('packaging.connection_check', text='接触、法向止退与路径检查')
            layout.label(text='四处连接及整盒实体验收' if connections.mounted.selected(document) else
                              '独立试件；不授予整盒装配通过')
            layout.label(text='直角几何；保持力与工艺未校准')
        if tube.selected(document):
            layout.label(text=tube.LABEL)
            layout.label(text='一张参考膜；外对内搭接纵封、内对内底封')
            layout.label(text='固定未校准外观；非强度或容量验证')
        if softbag.is_film(document) and not tube.selected(document):
            from bl_packaging import arc_bottom
            if not arc_bottom.selected(document) and document.template_id not in {softbag.ZIPPER, softbag.SPOUT}:
                layout.operator('packaging.softbag_condition', text='外观工况 · 固定 / 充气 / 抽空…')
            cfg = softbag.configuration(document)
            label = {'SEALED': '固定封合外观', 'INFLATED_APPEARANCE': '充气外观',
                     'VACUUM_APPEARANCE': '抽空外观 / 工况皱纹'}[cfg['condition']]
            layout.label(text='当前：'+label+' · 未校准')
            layout.label(text='顶部开口；不表示密闭气体或真空求解')
        if document.extensions.get('easy_open'):
            layout.label(text="易开上盖 · 插口结构的附加特征")
            layout.label(text="槽孔、缺口和拉片；胶带仅位置指南")
            layout.label(text="未校准撕裂力；无撕裂运动")
        if document.template_id == templates.POUCH:
            from bl_packaging import roll_top
            layout.operator('packaging.roll_top', text='卷口铁丝封 · 添加 / 编辑…').action = 'EDIT'
            if roll_top.selected(document):
                layout.operator('packaging.roll_top', text='移除卷口铁丝封').action = 'REMOVE'
                layout.label(text='卷边和扁条均为外观；非气密、非保持力验证')
            layout.label(text="三边封袋 · 封合外观预览")
            p = document.parameters
            layout.label(text="膜片 {:g} × {:g} mm；封宽 {:g} mm".format(
                p['POUCH_WIDTH'].value, p['POUCH_HEIGHT'].value, p['SEAL_WIDTH'].value))
            layout.label(text="左 / 右 / 底封合；顶部开口")
            layout.label(text="未封名义区域：{:g} × {:g} mm".format(
                p['UNSEALED_NOMINAL_WIDTH'].value, p['UNSEALED_NOMINAL_HEIGHT'].value))
            report = preview.STATES.get(root.as_pointer(), {}).get('pouch', {})
            if report and not root.get(preview.ERROR):
                layout.label(text="封带配对误差：{:.6f} mm".format(report['paired_seal_max_distance_mm']))
                layout.label(text="开口中心间距：{:.3f} mm".format(report['open_top_center_gap_mm']))
            layout.label(text="外观工况；未经材料校准")
            layout.label(text="底封过渡有几何伸长；不作为容量")
        if softbag.selected(document):
            if document.template_id == softbag.ZIPPER:
                layout.operator('packaging.zipper_state', text='拉链几何启闭…')
            layout.label(text=softbag.LABELS[document.template_id])
            is_zipper = document.template_id == softbag.ZIPPER
            is_spout = document.template_id == softbag.SPOUT
            layout.label(text='两膜 / 真实孔 / 内置法兰；未加盖' if is_spout else
                              '两膜 / 两轨 / 安装翼；顶部开口' if is_zipper else '参考膜片 / 设计褶 / 逐层封合；顶部开口')
            report = preview.STATES.get(root.as_pointer(), {}).get('pouch', {})
            if report and not root.get(preview.ERROR):
                layout.label(text='封带配对误差：{:.6f} mm'.format(report['paired_seal_max_distance_mm']))
                layout.label(text='离散三角面自交：{:d}'.format(report['discrete_triangle_intersections']))
                if is_zipper:
                    layout.label(text='拉链开启量：{:.3f}'.format(report['zipper_progress']))
                    layout.label(text='型材实体穿透：{:d}'.format(report['penetration_count']))
                if is_spout:
                    layout.label(text='法兰封合环：{:.3f} mm²'.format(report['annular_contact_area_mm2']))
                    layout.label(text='背膜净空：{:.3f} mm'.format(report['back_clearance_mm']))
                    layout.label(text='塑料实体穿透：{:d}'.format(report['penetration_count']))
                if report.get('max_sampled_stretch_ratio') is not None:
                    layout.label(text='几何伸长 {:.2%} / 压缩 {:.2%}'.format(
                        report['max_sampled_stretch_ratio'], report['max_sampled_compression_ratio']))
            layout.label(text='未加盖开口吸嘴；封合强度和气密未校准' if is_spout else
                              '几何启闭；压合力与保持力未校准' if is_zipper else '未校准外观；双面可封膜材尚未验证')
            layout.label(text='不表示灌装容量、封合强度或抗倾倒性能')


class VIEW3D_PT_packaging_folding(Panel):
    bl_label = "折起与装配"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"
    bl_parent_id = 'VIEW3D_PT_packaging_planar'

    @classmethod
    def poll(cls, context):
        return _paper_sidebar_poll(context)

    def draw(self, context):
        from bl_packaging import compensation, drawer, preview, structures
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        root, document = _sidebar_document(context)
        layout.prop(root, 'packaging_fold_t', slider=True)
        layout.operator('packaging.fold_pose', text="展开 t = 0").t = 0.
        layout.operator('packaging.fold_pose', text="折好 t = 1").t = 1.
        layout.operator('packaging.fold_keys', text="创建折起关键帧…")
        layout.prop(root, 'packaging_use_thickness')
        state = preview.STATES.get(root.as_pointer(), {})
        if structures.selected(document):
            if drawer.related(document):
                try:
                    controller = drawer.roots(document)['SLEEVE']
                    layout.prop(controller, 'packaging_slide_u', slider=True)
                    layout.label(text="抽拉与折起独立；两件先折好")
                    layout.operator('packaging.drawer_check', text="验收全配对连续抽拉…")
                except ValueError as error:
                    _draw_text(layout, str(error), columns=36)
            layout.operator('packaging.verify_fold_path', text="验收实体装配与折起路径")
            if not root.get(preview.ERROR):
                collision = state.get('collision', {})
                layout.label(text="全部实体穿透：{} 对".format(collision.get('physical_penetration_pairs', '?')))
                if state.get('t') == 1:
                    layout.label(text="装配："+("通过" if collision.get('assembly', {}).get('passed') else "未通过"))
            layout.label(text="全实体离散与关键对连续分别报告")
            if document.template_id == structures.MAILER:
                layout.label(text="插接 / 夹持几何")
                layout.label(text="未验证锁扣保持力")
            return
        layout.operator('packaging.collision_report', text="纸厚与碰撞明细…")
        layout.operator('packaging.verify_fold_path', text="验收有限压痕折起路径")
        if root.get(preview.ERROR):
            return
        report = state.get('closure', {})
        if report and abs(state.get('t', 0.)-1.) < 1e-6:
            thick = state.get('thickness', False)
            layout.label(text=("糊口内侧间隙：{:.6f} mm".format(report['GLUE_MAIN']['min_signed_inner_gap_mm'])
                               if thick else "糊口对应距离：{:.6f} mm".format(report['GLUE_MAIN']['max_distance_mm'])))
            for role, label in (('TUCK_TOP', '上插舌'), ('TUCK_BOTTOM', '下插舌')):
                gap = report[role]['min_signed_inner_gap_mm'] if thick else report[role]['max_abs_gap_mm']
                layout.label(text=label+"内侧间隙：{:.6f} mm".format(gap))
                if not report[role]['inside_target']:
                    layout.label(text=label+"投影不在目标面内", icon='ERROR')
        if state.get('thickness'):
            collision = state.get('collision', {})
            layout.label(text="未允许穿透 {:d}；设计叠合穿透 {:d}".format(
                len(collision.get('collisions', [])), len(collision.get('allowed_overlaps', []))),
                icon='ERROR' if collision.get('physical_penetration_pairs') else 'CHECKMARK')
            layout.label(text="局部压痕交叠 {:d}；全部 {:d} 对".format(
                len(collision.get('crease_model_overlaps', [])), collision.get('checked_pairs', 0)))
            layout.label(text="红色面板与负间隙表示穿透")
        else:
            layout.label(text="零厚度预览；可开启纸厚检查")
        readiness = state.get('collision', {}).get('readiness')
        if readiness:
            layout.label(text="末帧几何装配："+("通过" if readiness['final_geometric_assembly_ready'] else "尚未通过"))
            layout.label(text="离散路径："+("通过" if readiness['sampled_fold_path_ready'] else "尚未通过"))
        if not compensation.selected(document):
            layout.label(text="当前刀模未配置有限压痕净空")


class VIEW3D_PT_packaging_manufacturing(Panel):
    bl_label = "材料与压痕"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"
    bl_parent_id = 'VIEW3D_PT_packaging_planar'
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return _paper_sidebar_poll(context)

    def draw(self, context):
        from bl_packaging import manufacturing, structures
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        _root, doc = _sidebar_document(context)
        if structures.selected(doc):
            p = doc.parameters
            layout.label(text="实心纸板 · 有限压痕")
            for key, label in (('THICKNESS', '公称纸厚'), ('COMPRESSED_CALIPER', '压后厚度'),
                               ('BEND_WIDTH', '展开弯曲区宽')):
                layout.label(text=label+"：{:g} mm".format(p[key].value))
            layout.operator('packaging.structural_dimensions', text="编辑纸厚与有限压痕…").action = 'EDIT'
            layout.label(text="连接几何共同决定转轴与面板位置")
            layout.label(text="材料与制造未经校准")
            if doc.template_id == structures.MAILER:
                layout.label(text="双设计折线保留真实中间带")
                layout.label(text="不代表瓦楞工艺已验证")
            return
        card, rows = manufacturing.material(doc), manufacturing.profiles(doc)
        layout.label(text=card['name']+' · '+card['structure'])
        layout.label(text="公称 {:g} mm；纸纹沿盒高".format(card['caliper_mm']))
        if card['compressed_caliper_mm'] is not None:
            layout.label(text="记录压后厚度 {:g} mm".format(card['compressed_caliper_mm']))
        layout.operator('packaging.material_config', text="材料与纸厚配置…")
        layout.operator('packaging.crease_config', text="默认 / 单条压痕与转轴…")
        layout.label(text="已配置 {:d} / {:d} 条压痕".format(
            sum(row['configured'] for row in rows.values()), len(rows)))
        missing = sum(not row['geometry_supported'] for row in rows.values())
        if missing:
            layout.label(text="{:d} 条工艺几何待实现，厚度预览暂停".format(missing), icon='ERROR')
        else:
            offsets = [row['effective_axis_offset_mm'] for row in rows.values()]
            layout.label(text="轴内偏 {:g} ～ {:g} mm".format(min(offsets), max(offsets)))
        layout.label(text="材料力学与制造未经校准")


class VIEW3D_PT_packaging_output(Panel):
    bl_label = "输出"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"
    bl_parent_id = 'VIEW3D_PT_packaging_planar'
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return _sidebar_document(context) is not None

    def draw(self, context):
        from bl_packaging import artwork, layout as print_layout, preview, templates
        layout = self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        root, document = _sidebar_document(context)
        layout.operator('packaging.export_planar', text="导出刀模 SVG（mm）…")
        layout.operator('packaging.export_document', text="导出文档 JSON…")
        layout.operator('packaging.export_artwork', text="导出印刷对位模板 SVG…")
        layout.operator('packaging.load_artwork', text="载入整页印刷稿 PNG / TIFF…")
        if root.get(artwork.IMAGE_KEY):
            layout.label(text=root[artwork.IMAGE_KEY], icon='IMAGE_DATA')
            layout.operator('packaging.clear_artwork', text="清除印刷稿")
            shown = preview.find(root)
            if shown and shown.data.get('packaging_artwork_status') == 'LAYOUT_CHANGED_RELOAD':
                _draw_text(layout, "结构已变更，请按新模板重新载入印刷稿", columns=36)
        page = print_layout.describe(document)
        layout.label(text="印刷整页 {:g} × {:g} mm".format(*page['size_mm']))
        layout.label(text="隐藏工艺辅助层后整页输出；勿裁边")
        layout.label(text="在材质预览或渲染中查看印刷")
        layout.label(text="材质与灯光另设；非校准印刷打样")
        from bl_packaging import softbag
        if softbag.is_film(document):
            layout.label(text="封合外观未经材料校准")


class VIEW3D_PT_packaging_legend(Panel):
    bl_label = "业务图例（区域可叠加）"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "包装"
    bl_parent_id = 'VIEW3D_PT_packaging_structure'
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return _sidebar_document(context) is not None

    def draw(self, _context):
        from bl_packaging import visualization
        for text in visualization.LEGEND:
            self.layout.label(text=text)


class PACKAGING_OT_preview_update(Operator):
    """引用有效时恢复标记并重建派生预览；不会修改刀模坐标"""

    bl_idname = 'packaging.preview_update'
    bl_label = '更新包装预览与业务标记'

    @classmethod
    def poll(cls, context):
        return _active_packaging(context)

    def execute(self, context):
        from bl_packaging import preview
        try:
            root = _adapter().root_for(context)
            preview.ensure(root)
            preview.redraw()
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_fold_pose(Operator):
    """按文档铰链设置折起量，引用失效则保留上一次有效网格"""

    bl_idname = 'packaging.fold_pose'
    bl_label = '设置纸盒折起量'
    t: FloatProperty(name='折起量 t', min=0., max=1., default=1.)

    @classmethod
    def poll(cls, context):
        return _paper_sidebar_poll(context)

    def execute(self, context):
        from bl_packaging import preview
        try:
            root = _adapter().root_for(context)
            if not root.get(preview.ENABLED, False):
                preview.ensure(root)
            preview.set_fold(root, self.t)
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_fold_keys(Operator):
    """只为显示控制 t 添加两端关键帧；时间轴倒放回到同一张刀模"""

    bl_idname = 'packaging.fold_keys'
    bl_label = '创建纸盒折起关键帧'
    start_frame: IntProperty(name='展开帧', default=1)
    end_frame: IntProperty(name='折好帧', default=90)

    @classmethod
    def poll(cls, context):
        return _paper_sidebar_poll(context)

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=420)

    def execute(self, context):
        from bl_packaging import folding, preview
        try:
            root = _adapter().root_for(context)
            if self.end_frame <= self.start_frame:
                raise ValueError('折好帧必须大于展开帧')
            from bl_packaging import structures
            doc = preview.valid_document(root)
            if structures.selected(doc):
                structures.tree(doc)
            else:
                folding.transforms(folding.prepare(doc), 0.)
            preview.ensure(root)
            previous = float(root.packaging_fold_t)
            preview.set_fold(root, 0.)
            root.keyframe_insert(data_path='packaging_fold_t', frame=self.start_frame)
            preview.set_fold(root, 1.)
            root.keyframe_insert(data_path='packaging_fold_t', frame=self.end_frame)
            preview.set_fold(root, previous)
            context.scene.frame_start = self.start_frame
            context.scene.frame_end = self.end_frame
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class PACKAGING_OT_drawer_check(Operator):
    """折好组件之间的纯平移全配对检查；不代表旋转折起全过程连续通过"""
    bl_idname='packaging.drawer_check'
    bl_label='抽屉盒配合与连续抽拉'

    def execute(self,context):
        from bl_packaging import drawer,preview
        try:
            doc=preview.valid_document(_adapter().root_for(context))
            parts=drawer.roots(doc)
            self._report=drawer.verify_translation(*(_adapter().load(parts[r]) for r in ('SLEEVE','TRAY')))
        except (ValueError,RuntimeError) as error:
            self.report({'ERROR'},str(error))
            return {'CANCELLED'}
        self.report({'INFO'} if self._report['continuous_translation_passed'] else {'WARNING'},
                    '跨件 {:d} 对；纯平移连续{}'.format(self._report['checked_cross_pairs'],
                        '通过' if self._report['continuous_translation_passed'] else '未通过'))
        return {'FINISHED'}

    def invoke(self,context,_event):
        if self.execute(context)=={'CANCELLED'}:
            return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self,width=620)

    def draw(self,_context):
        report=self._report
        self.layout.label(text='全部跨件实体对：{:d}；行程 {:.4f} mm'.format(report['checked_cross_pairs'],report['stroke_mm']))
        self.layout.label(text='正向 / 反向穿透区间：{} / {}'.format(len(report['forward_penetration_intervals']),
                                                              len(report['backward_penetration_intervals'])))
        self.layout.label(text='固定朝向的折好组件抽拉；不包含旋转折起路径或材料物理')


class PACKAGING_OT_verify_fold_path(Operator):
    """验收全部刚片、角部和有限压痕实体的离散折起路径"""

    bl_idname = 'packaging.verify_fold_path'
    bl_label = '验收有限压痕折起路径'

    @classmethod
    def poll(cls, context):
        from bl_packaging import compensation, structures
        root = _adapter().root_for(context)
        try:
            return root is not None and (structures.selected(_adapter().load(root)) or
                                          compensation.selected(_adapter().load(root)) is not None)
        except ValueError:
            return False

    def execute(self, context):
        from bl_packaging import preview
        try:
            result = preview.verify_fold_path(_adapter().root_for(context))
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        self.report({'INFO'} if result['sampled_passed'] else {'WARNING'},
                    '末帧{}；离散路径{}（{} 个姿态）；关键运动对连续{}；全路径连续尚未证明'.format(
                        '通过' if result.get('final_pose_passed', result.get('final_passed')) else '未通过',
                        '通过' if result['sampled_passed'] else '未通过', result['sample_count'],
                        '通过' if result.get('critical_pairs_continuous_proven',
                            result.get('continuous',{}).get('critical_pairs_proven',False)) else '未通过'))
        return {'FINISHED'}


class PACKAGING_OT_collision_report(Operator):
    """启用刚片纸厚，报告当前姿态穿透和局部允许叠合；不修改刀模或自动避碰"""

    bl_idname = 'packaging.collision_report'
    bl_label = '纸厚与碰撞报告'
    section: EnumProperty(name='查看', items=(('SUMMARY', '摘要', ''), ('COLLISIONS', '穿透', ''),
                                            ('ALLOWED', '设计叠合', ''), ('CREASES', '压痕', ''),
                                            ('DIAGNOSIS', '归因', ''), ('ASSEMBLY', '装配约定', ''),
                                            ('READINESS', '门槛', ''), ('PATH', '路径', '')), default='SUMMARY')
    page: IntProperty(name='页码', default=1, min=1)

    @classmethod
    def poll(cls, context):
        from bl_packaging import templates
        root = _adapter().root_for(context)
        try:
            return root is not None and _adapter().load(root).template_id in templates.CARTON_TEMPLATES
        except ValueError:
            return False

    def execute(self, context):
        from bl_packaging import preview
        try:
            root = _adapter().root_for(context)
            preview.set_thickness(root, True)
            state = preview.STATES[root.as_pointer()]
            self._report = state['collision']
            self._t = state['t']
            self._caliper = _adapter().load(root).parameters['THICKNESS'].value
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        count = len(self._report['collisions'])
        self.report({'WARNING'} if self._report['physical_penetration_pairs'] else {'INFO'},
                    '当前姿态：{:d} 对未允许穿透，{:d} 对设计叠合穿透'.format(
            count, len(self._report['allowed_overlaps'])))
        return {'FINISHED'}

    def invoke(self, context, _event):
        result = self.execute(context)
        if result == {'CANCELLED'}:
            return result
        return context.window_manager.invoke_props_dialog(self, width=780)

    def draw(self, _context):
        layout = self.layout
        layout.prop(self, 'section', expand=True)
        report = self._report
        finite = report.get('finite_crease')
        if finite:
            layout.label(text='t = {:.6f}；纸厚 {:g} mm；有限压痕实体 {:d} 块'.format(
                self._t, self._caliper, finite['solid_count']))
        else:
            offsets = [row['effective_axis_offset_mm'] for row in report['manufacturing']['creases'].values()]
            layout.label(text="t = {:.6f}；纸厚 {:g} mm；轴内偏 {:g} ～ {:g} mm".format(
                self._t, self._caliper, min(offsets), max(offsets)))
        layout.label(text="检查 {:d} 对；整对排除 {:d}；局部压痕交叠 {:d}；仅接触 {:d}".format(
            report['checked_pairs'], len(report['hinge_pairs_excluded']),
            len(report['crease_model_overlaps']), len(report['touching'])))
        if self.section == 'COLLISIONS':
            layout.label(text="未允许的实体穿透：{:d} 对；深度为最小分离位移（mm）".format(len(report['collisions'])))
            pages = max(1, (len(report['collisions'])+11)//12)
            page = min(self.page, pages)
            layout.prop(self, 'page')
            layout.label(text="第 {:d} / {:d} 页".format(page, pages))
            for item in report['collisions'][(page-1)*12:page*12]:
                layout.label(text='{} ↔ {}：{:.6f} mm · {}'.format(
                    *item['regions'], item['depth_mm'], item['category_label']), icon='ERROR')
        elif self.section == 'ALLOWED':
            layout.label(text="设计叠合范围内仍有 {:d} 对穿透；不算无干涉通过".format(
                len(report['allowed_overlaps'])))
            for item in report['allowed_overlaps']:
                layout.label(text='{} ↔ {}：{:.6f} mm · {}'.format(
                    *item['regions'], item['depth_mm'], item['rule']))
            _draw_section(layout, "名单范围", "糊口：LEFT 上平移后的襟片接触块；插舌：对应防尘翼靠背面边缘的一纸厚窄带。")
        elif self.section == 'CREASES':
            if finite:
                _draw_section(layout, '有限压痕', '展开弯曲区按定弧长弯曲，压后厚度参与两端连接位置。每段都是闭合实体，与全部面板和压痕共同检测，没有穿透豁免。')
                layout.label(text='连接最大残差 {:.9f} mm；每条 {:d} 段；未经材料标定'.format(
                    finite['max_attachment_error_mm'], finite['segments_per_crease']))
                return
            _draw_section(layout, "局部模型", "只容许整段交叠都在有限压痕带内；半径暂取一纸厚，未经校准。超出范围或转轴错位仍报穿透。")
            layout.label(text="近似带半径不是压痕槽宽；实际工具配置见压痕窗口")
            for item in report['crease_model_overlaps']:
                layout.label(text='{} ↔ {}：深 {:.6f} mm；带半径 {:g} mm'.format(
                    *item['regions'], item['depth_mm'], item['relief']['radius_mm']))
        elif self.section == 'DIAGNOSIS':
            layout.label(text="按角色与交叠范围归组；候选原因仍需尺寸和压痕试验验证")
            for group in report['diagnosis_groups'].values():
                layout.label(text='{}：未允许 {}；设计叠合 {}；压痕 {}'.format(
                    group['label'], group['collisions'], group['allowed_overlaps'], group['crease_model_overlaps']))
        elif self.section == 'ASSEMBLY':
            layout.label(text="层序：左壁外 / 糊口内；目标壁外 / 插舌内；盖翼外 / 防尘翼内")
            layout.label(text="面接触目标 {:g} mm；制造净空未校准；每页 6 项".format(
                report['readiness']['nominal_contact_gap_mm']))
            rows = report['assembly']['measurements']
            pages = max(1, (len(rows)+5)//6)
            page = min(self.page, pages)
            layout.prop(self, 'page')
            layout.label(text="第 {:d} / {:d} 页".format(page, pages))
            for row in rows[(page-1)*6:page*6]:
                layout.label(text='{} [{}] → {} [{}]'.format(
                    row['source'], row['source_side'], row['target'], row['target_side']))
                if 'min_signed_gap_mm' in row:
                    layout.label(text='    间隙 {:.6f} ～ {:.6f} mm；目标区域内：{}'.format(
                        row['min_signed_gap_mm'], row['max_signed_gap_mm'], row['projected_inside_target']))
                elif 'max_reference_edge_distance_mm' in row:
                    layout.label(text='    参考边距离 {:.6f} mm'.format(row['max_reference_edge_distance_mm']))
                    if 'max_closure_residual_mm' in row:
                        layout.label(text='    有限糊口连接闭合残差 {:.9f} mm'.format(row['max_closure_residual_mm']))
                else:
                    layout.label(text='    边缘净空：'+('有实体穿透' if row['has_volume_penetration'] else '无实体穿透'))
        elif self.section == 'READINESS':
            labels = {'MATERIAL_DEFINED': '指定材料结构', 'CREASES_CONFIGURED': '配置每条压痕工艺',
                      'CREASE_GEOMETRY_SUPPORTED': '对应工艺几何已支持', 'FINAL_POSE': '处于 t=1',
                      'NO_PHYSICAL_PENETRATION': '全部实体没有穿透', 'CONTACTS_SATISFIED': '闭合接触条件满足',
                      'NOMINAL_INNER_DIMENSIONS': '成品内参考尺寸符合输入', 'FINITE_CREASE_MODEL': '有限宽压痕模型',
                      'LAYER_PLACEMENT_SOLVED': '层序已经驱动装配让位', 'FOLD_PATH_CHECKED': '离散采样折起路径通过'}
            for row in report['readiness']['checks']:
                layout.label(text=('通过 · ' if row['passed'] else '待完成 · ')+labels[row['code']],
                             icon='CHECKMARK' if row['passed'] else 'INFO')
            _draw_section(layout, '当前范围', '材料和工艺配置参与轴位，但不代表已校准材料仿真。设计叠合中的穿透仍判未通过。')
        elif self.section == 'PATH':
            path = report.get('path')
            if path is None:
                layout.label(text='尚未验收当前文档的离散折起路径')
            else:
                layout.label(text='末帧：'+('通过' if path['final_pose_passed'] else '未通过'))
                layout.label(text='离散路径：'+('通过' if path['sampled_passed'] else '未通过'))
                layout.label(text='采样 {:d} 个姿态；最大顶点步距 {:g} mm；最大角步距 {:g}°'.format(
                    path['sample_count'], path['max_vertex_motion_mm'], path['max_angle_step_degrees']))
                layout.label(text='顺序：盒身 → 防尘翼 → 插舌预折 → 合盖 → 插入')
                if path.get('first_failure'):
                    layout.label(text='首次失败 t = {:.8f}'.format(path['first_failure']['t']), icon='ERROR')
                if path.get('incomplete_reason'):
                    _draw_text(layout, path['incomplete_reason'])
                sweep = path.get('continuous')
                if sweep:
                    status = ('通过' if sweep['critical_pairs_proven'] else
                              '发现穿透' if sweep['penetration_found'] else '未判定')
                    layout.label(text='关键运动对连续：'+status)
                    layout.label(text='覆盖 {:d} / {:d} 对；每条压痕 {:d} 段'.format(
                        sweep['pair_count'], sweep['all_solid_pair_count'], sweep['segments_per_crease']))
                    layout.label(text='压痕面片局部弦高上界 {:.6f} mm'.format(
                        sweep['local_crease_chord_error_bound_mm']))
                    unresolved = sum(stage['unresolved_pairs'] for stage in sweep['stages'])
                    if unresolved:
                        layout.label(text='{:d} 项区间预算或分辨率不足，未判定'.format(unresolved), icon='INFO')
            layout.label(text='全路径连续与光滑壳误差界：尚未证明；材料未经校准')
        else:
            layout.label(text="未允许穿透 {:d} 对；设计叠合穿透 {:d} 对".format(
                len(report['collisions']), len(report['allowed_overlaps'])))
            layout.label(text="局部压痕交叠另列；装配尚未通过制造验证")
            _draw_section(layout, "检测", "全部闭合实体检测，包含完全包容和边面相交；接触检查包括面侧、间隙和有限覆盖。")
            _draw_section(layout, "未校准", "有限压痕样机使用显式净空刀模配置；材料压缩、回弹、折叠力和摩擦尚未标定。" if finite else
                          "补偿系数保持 0，不自动移动面板或修正刀模。负间隙与其余穿透如实报告。")
            _draw_section(layout, "范围", "只检测当前姿态；时间轴逐帧重算，不是连续扫掠证明，也不求解纸板变形或避碰路径。")


class PACKAGING_OT_business_hover(Operator):
    """后台传递鼠标事件，为有效的包装区域显示业务说明"""

    bl_idname = 'packaging.business_hover'
    bl_label = '包装区域悬停说明'
    bl_options = {'INTERNAL'}

    def invoke(self, context, _event):
        from bl_packaging import overlay
        self._window = context.window.as_pointer()
        if self._window in overlay.TRACKING:
            return {'CANCELLED'}
        self._generation = overlay.GENERATION
        overlay.TRACKING.add(self._window)
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        from bl_packaging import overlay
        if self._generation != overlay.GENERATION:
            return {'CANCELLED'}
        if event.type == 'MOUSEMOVE':
            overlay.record(context, event)
        return {'PASS_THROUGH'}


classes = (
    PACKAGING_OT_term_info,
    PACKAGING_OT_route_info,
    VIEW3D_MT_packaging_common,
    VIEW3D_MT_packaging_carton,
    VIEW3D_MT_packaging_flexible,
    VIEW3D_MT_packaging_routes,
    VIEW3D_MT_packaging_terms,
    PACKAGING_OT_catalog_info,
    VIEW3D_MT_packaging_catalog,
    PACKAGING_OT_planar_dimensions,
    PACKAGING_OT_softbag_dimensions,
    PACKAGING_OT_zipper_state,
    PACKAGING_OT_softbag_condition,
    PACKAGING_OT_roll_top,
    PACKAGING_OT_connection_dimensions,
    PACKAGING_OT_connection_check,
    PACKAGING_OT_structural_dimensions,
    PACKAGING_OT_material_config,
    PACKAGING_OT_crease_config,
    PACKAGING_OT_check_planar,
    PACKAGING_OT_export_planar,
    PACKAGING_OT_export_document,
    PACKAGING_OT_export_artwork,
    PACKAGING_OT_load_artwork,
    PACKAGING_OT_clear_artwork,
    PACKAGING_OT_preview_update,
    PACKAGING_OT_fold_pose,
    PACKAGING_OT_fold_keys,
    PACKAGING_OT_verify_fold_path,
    PACKAGING_OT_drawer_check,
    PACKAGING_OT_collision_report,
    PACKAGING_OT_business_hover,
    VIEW3D_MT_packaging_new_carton,
    VIEW3D_MT_packaging_new_pouch,
    VIEW3D_MT_packaging,
    VIEW3D_PT_packaging_planar,
    VIEW3D_PT_packaging_structure,
    VIEW3D_PT_packaging_folding,
    VIEW3D_PT_packaging_manufacturing,
    VIEW3D_PT_packaging_output,
    VIEW3D_PT_packaging_legend,
)
