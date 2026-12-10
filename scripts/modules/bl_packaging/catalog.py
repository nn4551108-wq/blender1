# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Read-only product taxonomy. Entries are not persistent document object types.

An available template exposes only its actual tested scope. Industry examples are
descriptive references, never claims of conformance to a numbered standard.
"""

from dataclasses import dataclass

from . import compensation, connections, easy_open, softbag, structures, templates, tube

DIMENSIONS = {
    'STRUCTURE': ('结构家族', ('直插口盒', '反插口盒', '套盒', '抽屉盒', '折叠邮寄盒 / 飞机盒',
                              '三边封袋', '风琴褶袋', '底褶袋', '自立袋', '单膜筒状袋')),
    'CONNECTION': ('连接方式', ('糊合', '插接', '自锁 / 锁扣', '钉合', '热封', '胶带封口',
                                '卷口铁丝封', '搭接纵封', '拉链', '吸嘴')),
    'OPENING_FEATURE': ('开启 / 加工特征', ('撕裂线', '易撕缺口', '拉片', '胶带位置', '撕拉带',
                                         '穿孔', '开窗', '二次封口')),
    'MATERIAL_PROCESS': ('材料 / 工艺', ('实心纸板', '瓦楞', '复合膜', '单压痕', '双压痕',
                                       '粘接配置', '封合配置')),
}


@dataclass(frozen=True)
class Entry:
    label: str
    connections: tuple[str, ...]
    features: tuple[str, ...]
    material_process: str
    dimension_basis: str
    validation: str
    next_increment: int
    template_id: str | None = None
    ui_template: str | None = None
    compensation_profile: str | None = None
    standard_reference: str = '自定义结构；未声明 ECMA / FEFCO 编号'
    feature_profile: str | None = None


ENTRIES = {
    'STRAIGHT_TUCK': Entry('直插口盒', ('糊合', '插接'), ('上下同向插舌',),
                          '单压痕、零胶层几何；材料结构与力学未经校准', '内参考平面 L × W × H，mm',
                          '八组尺寸 / 工艺：端点表、末帧全实体、离散路径与关键配对连续检查', 1,
                          templates.CARTON, 'CARTON', compensation.PROFILE),
    'REVERSE_TUCK': Entry('反插口盒', ('糊合', '插接'), ('上插舌到 BACK；下插舌到 FRONT',),
                         '单压痕、零胶层几何；材料结构与力学未经校准', '内参考平面 L × W × H，mm',
                         '两组尺寸 / 工艺：独立端点表、末帧全实体、离散路径与关键配对连续检查', 1,
                         templates.REVERSE_CARTON, 'REVERSE_CARTON', compensation.REVERSE_PROFILE),
    'THREE_SIDE_SEAL': Entry('三边封袋', ('热封',), ('顶部开口', '角部设计焊区'),
                            '两张参考膜片；未指定复合膜材料卡', '膜片外裁切宽 × 高，mm；未封区域不是容量',
                            '二维膜片 / 封带 / 开口 / UV；C++ 派生封合外观与印刷对位，非校准成形', 2,
                            templates.POUCH, 'POUCH'),
    'TEAR_OPEN': Entry('纸盒撕拉与易开特征', (), ('双排去料槽', '双 V 缺口', '保留起拉片', '内面胶带位置'),
                      '有限压痕单纸板；胶带仅零厚度位置指南，无粘接强度声明',
                      '附加到插口结构的 LID_TOP；不是新盒型',
                      '独立 202 边表、真实去料、实体装配与路径；无撕裂动画 / 断裂标定', 3,
                      ui_template='CARTON', compensation_profile=compensation.PROFILE,
                      feature_profile=easy_open.PROFILE),
    'SLEEVE': Entry('套盒', ('糊合',), ('两端开口', '左壁内糊口'), '实心纸板有限压痕；零胶层、未经校准',
                    '内件包络、糊口占用、每侧可用净空和轴向切长分别记录',
                    '两规格独立端点表；全实体、内件包络、离散与糊口关键配对连续检查', 4,
                    structures.SLEEVE, 'SLEEVE'),
    'DRAWER': Entry('抽屉盒', ('糊合', '插接'), ('独立抽拉行程', '四角糊合托盘'),
                    '两个独立实心纸板文档；零胶层，未经材料校准',
                    '托盘外包络、套筒内参考、糊口占用与净空分别记录',
                    '独立二维表、各件装配、跨件全部实体纯平移连续碰撞；引用共同失效', 4,
                    ui_template='DRAWER'),
    'MAILER': Entry('折叠邮寄盒 / 飞机盒', ('插接 / 夹持',), ('连体盖', '真实插耳槽口', '双折线卷折侧壁'),
                   '首版实心纸板有限压痕；不代表瓦楞工艺或锁扣保持力已校准',
                   '含外前裙的闭合外包络 W × L × H；净空、槽口和中间带单独记录',
                   '两规格端点表、局部双缝、全实体与装配、离散及关键机械配对连续检查', 4,
                   structures.MAILER, 'MAILER',
                   standard_reference='行业归于 FEFCO 04 类，常见 0427；实际刀模未经核对，不声明符合该编号'),
    'STAPLED': Entry('钉合 · 预冲孔搭接试件', ('钉合',), ('实际钉孔', '有限钉冠与折脚'),
                     '方截面钉丝、直角理想化；不模拟穿刺和保持力',
                     '独立双层试件；尚未自动挂到任意纸盒', '两规格独立表、全部实体接触与法向止退', 4,
                     connections.STAPLE, 'CONNECTION_STAPLE'),
    'ROLL_TOP': Entry('卷口铁丝封 · 三边封附加特征', ('卷口铁丝封',), ('独立卷边余量', '扁条端部折回'),
                      '显示径向间距不是膜厚；不表示气密或保持力', '沿原膜片毫米坐标，附加到三边封',
                      '两规格独立卷边表、C++ 中性线弧长、铁丝干涉拒绝与交付', 5, ui_template='ROLL_TOP'),
    'TUBE': Entry(tube.LABEL, ('搭接纵封', '底部热封'), ('一张连续参考膜', '顶部开口'),
                   '纵封 OUTER/INNER；底封 INNER/INNER；角部第三层未经工艺校准',
                   '整张膜外裁切宽高；扣除搭接才是名义周长，mm',
                   '独立两规格拓扑表、C++ 固定外观、原 UV；不表示容量或封合强度', 5,
                   tube.TEMPLATE, 'SOFTBAG_TUBE'),
    'MORE_LOCKS': Entry('T 形折耳插锁 · 独立试件', ('独立插锁',), ('接收槽', '折耳插入', '展开止退'),
                        '理想直角折耳；非校准压痕、保持力或通用锁扣库',
                        '与邮寄盒盖耳分开冻结', '两规格独立表、接触与拔出阻挡；纯平移连续、展开采样', 4,
                        connections.LOCK, 'CONNECTION_LOCK'),
    'STAPLED_TRAY': Entry(connections.mounted.LABELS[connections.mounted.STAPLE], ('钉合',), ('四处真实冲孔',),
                         '预冲孔方丝钉；不模拟刺入或保持力', '有限压痕托盘外尺寸，毫米',
                         '两规格独立表；四处接触、双向法向止退、全盒实体碰撞', 4,
                         connections.mounted.STAPLE, 'CONNECTION_TRAY_STAPLE'),
    'LOCKED_TRAY': Entry(connections.mounted.LABELS[connections.mounted.LOCK], ('独立锁销',), ('双肩折耳', '挡帽'),
                        '具体理想连接件；材料与制造未校准', '四角搭接托盘；独立槽口和安装方向',
                        '四处接触及全盒；直线安装连续检查、耳旋转采样', 4,
                        connections.mounted.LOCK, 'CONNECTION_TRAY_LOCK'),
    'OTHER_BASES': Entry('弧封底褶袋 · 独立底膜', ('热封',), ('弦线弧封', '独立设计褶'),
                         '仅此底型固定外观；封带沿参考纵向量宽', '5C 矩形底撑不代表通用自立袋',
                         '独立两规格表、封带层序和配对、C++ 外观及原 UV', 5, softbag.ARC, 'SOFTBAG_ARC'),
    'ZIPPER': Entry('三边封袋 · 单轨 T/C 拉链', ('型材啮合', '膜片热封界面'), ('指定截面启闭',),
                    '两条真实型材；指定端压过渡，未经材料校准', '独立 T/C 截面，不代表供应商型材库',
                    '两规格独立表、翼安装、肩唇接触、法向止退和离散启闭', 5, softbag.ZIPPER, 'SOFTBAG_ZIPPER'),
    'SPOUT': Entry('三边封袋 · 前膜开孔吸嘴（未加盖）', ('刚性法兰', '环形热封界面'), ('未加盖通孔',),
                   '真实前孔、有限管壁和内置法兰；固定未校准外观', '独立 32 边形参考，不代表供应商螺纹件',
                   '两规格独立表、安装面和环带覆盖、整袋相交与背膜净空', 5, softbag.SPOUT, 'SOFTBAG_SPOUT'),
    'GUSSET': Entry('侧风琴褶袋 · 四膜片', ('热封',), ('参考膜片上的设计褶', '逐层褶底封合'),
                    '褶底要求双面可封材料；未经材料与制造验证', '四张外裁切膜片；设计褶不随外观改写',
                    '独立两规格表、C++ 固定外观、原 UV；非校准薄壳成形', 5,
                    softbag.SIDE, 'SOFTBAG_SIDE'),
    'BOTTOM_GUSSET': Entry('底褶袋 · 独立底膜', ('热封',), ('底膜参考褶', '侧底四层封合'),
                           '三张膜片；双面可封材料未经验证', '前后膜 W×H、底膜 W×G；局部坐标 mm',
                           '独立两规格表、C++ 派生底褶、封带 / UV 检查；未校准外观', 5,
                           softbag.BOTTOM, 'SOFTBAG_BOTTOM'),
    'STAND_UP': Entry('自立外观袋 · 矩形独立底膜', ('热封',), ('底撑展开', '封带裙边'),
                      '独立底膜；非通用自立袋或已校准 Doypack',
                      '底膜平面、有效平底面积和裙边分别记录；不表示抗倾倒性能',
                      '独立两规格表、C++ 平底外观与来源交付；未校准材料 / 稳定性', 5,
                      softbag.STAND, 'SOFTBAG_STAND'),
}


def for_template(template_id):
    return next((entry for entry in ENTRIES.values() if entry.template_id == template_id), None)
