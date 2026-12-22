#include "WeakModes.hpp"
#include <QtWidgets>
namespace studio {
using namespace mono;
namespace {
QString label(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QString number(const J &v) {
    return QString::number(v.get<double>(), 'g', 5);
}
QString names(const J &a) {
    QStringList l;
    for (auto &n : a)
        l << label(n);
    return l.isEmpty() ? "无" : l.join("  ·  ");
}
QTableWidget *table(QStringList headers) {
    auto t = new QTableWidget(0, headers.size());
    t->setHorizontalHeaderLabels(headers);
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    t->verticalHeader()->hide();
    return t;
}
void append(QTableWidget *t, QStringList values) {
    auto i = t->rowCount();
    t->insertRow(i);
    for (int j = 0; j < values.size(); j++) {
        auto item = new QTableWidgetItem(values[j]);
        item->setToolTip(values[j]);
        t->setItem(i, j, item);
    }
}
} // namespace
WeakModes::WeakModes(const J &d, const J &resampling, QWidget *parent) : QDialog(parent) {
    setWindowTitle("可观测性与补采建议");
    setObjectName("weakModes");
    resize(910, 740);
    auto layout = new QVBoxLayout(this);
    auto line = [&](QString text) {
        auto l = new QLabel(text);
        l->setWordWrap(true);
        l->setTextFormat(Qt::PlainText);
        l->setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(l);
        return l;
    };
    auto &before = d.at("data"), &after = d.at("with_priors");
    int n = before.at("dimension");
    auto heading = line(QString("仅数据  %1 / %2    ·    加入偏置游走  %3 / %2    ·    先验最大信息占比  %4%")
                            .arg(before.at("rank").get<int>())
                            .arg(n)
                            .arg(after.at("rank").get<int>())
                            .arg(100 * d.at("prior_fraction").get<double>(), 0, 'f', 1));
    heading->setStyleSheet("background:#14394b;color:#a2e6df;font-size:16px;font-weight:bold;padding:12px");
    QStringList issues;
    for (auto &[k, v] : d.at("warnings").items())
        issues << label(v);
    auto advice = line(issues.isEmpty() ? "当前阈值下未检出退化。仍需留出、跨次与独立精度复核。"
                                        : issues.join("   ·   "));
    if (!issues.isEmpty())
        advice->setStyleSheet("color:#ffba77;padding:6px");
    auto &motion = d.at("motion");
    line(QString("锁定    %1    ·    时差触边    %2    ·    运动采样 %3    ·    平面法向 %4")
             .arg(names(d.at("locked")), names(d.at("boundary")))
             .arg(motion.at("rotation_samples").get<int>())
             .arg(motion.at("normal_samples").get<int>()));
    auto tabs = new QTabWidget;
    layout->addWidget(tabs, 1);
    auto pane = new QWidget;
    auto grid = new QHBoxLayout(pane);
    auto spectrum = table({"序号", "仅数据", "含先验"});
    spectrum->setObjectName("weakSpectrum");
    for (int i = 0; i < n; i++) {
        append(spectrum, {QString::number(i + 1), number(before.at("eigenvalues")[i]),
                          number(after.at("eigenvalues")[i])});
        for (int c : {1, 2}) {
            auto &s = c == 1 ? before : after;
            if (s.at("eigenvalues")[i] <= s.at("threshold"))
                spectrum->item(i, c)->setForeground(QColor("#ffba77"));
        }
    }
    grid->addWidget(spectrum, 4);
    auto panel = new QVBoxLayout;
    grid->addLayout(panel, 5);
    auto choice = new QComboBox;
    choice->setObjectName("weakDirection");
    vector<J> modes;
    for (int k : {0, 1}) {
        auto &s = k ? after : before;
        int modeNumber = 0;
        auto prefix = k ? "含先验" : "仅数据";
        if (s.at("weak_modes").empty()) {
            choice->addItem(QString("%1    ·    最小特征向量（满秩）").arg(prefix));
            modes.push_back(s.at("weakest"));
        } else
            for (auto &m : s.at("weak_modes")) {
                choice->addItem(QString("%1    ·    弱方向 %2").arg(prefix).arg(++modeNumber));
                modes.push_back(m);
            }
    }
    choice->addItem("最依赖先验的方向");
    modes.push_back(d.at("prior_direction"));
    panel->addWidget(choice);
    auto components = table({"参数", "特征尺度", "分量"});
    components->setObjectName("weakComponents");
    panel->addWidget(components);
    auto updateMode = [components, modes, params = d.at("parameters")](int ix) {
        components->setRowCount(0);
        for (int i = 0; i < int(params.size()); i++) {
            auto name = label(params[i]);
            double v = modes.at(ix).at(i);
            append(components, {name,
                                name.startsWith("R_")   ? "1°"
                                : name.startsWith("t_") ? "10 mm"
                                                        : "1 ms",
                                QString::number(v, 'f', 4)});
            if (std::abs(v) > .25)
                components->item(i, 2)->setForeground(QColor(v > 0 ? "#67ebca" : "#ffba77"));
        }
    };
    connect(choice, &QComboBox::currentIndexChanged, this, updateMode);
    updateMode(0);
    tabs->addTab(pane, "信息谱与方向");
    auto corr = table({"约束", "参数一", "参数二", "相关系数"});
    for (int k : {0, 1}) {
        auto &c = (k ? after : before).at("high_correlations");
        QString prefix = k ? "含先验" : "仅数据";
        if (c.empty())
            append(corr, {prefix, "—", "—", c.is_null() ? "秩亏，未计算" : "无 |ρ| ≥ 0.98"});
        else
            for (auto &r : c)
                append(corr, {prefix, label(d.at("parameters").at(r[0].get<int>())),
                              label(d.at("parameters").at(r[1].get<int>())), number(r[2])});
    }
    tabs->addTab(corr, "高相关项");
    if (resampling.is_object()) {
        auto t = table({"参数与单位", "段数", "均值下界", "均值上界"});
        for (auto &[key, v] : resampling.at("groups").items()) {
            auto &ci = v.at("mean_interval_95");
            append(t, {QString::fromStdString(key), QString::number(v.at("independent_fit_values").size()),
                       ci.is_null() ? "—" : number(ci[0]), ci.is_null() ? "—" : number(ci[1])});
        }
        tabs->addTab(t, "按段重采样 95%（独立性待核）");
    }
    line(QString("谱阈值    仅数据 %1    ·    含先验 %2    ·    消除干扰变量的秩 %3 / %4")
             .arg(number(before.at("threshold")), number(after.at("threshold")))
             .arg(before.at("nuisance_rank").get<int>())
             .arg(before.at("nuisance_dimension").get<int>()));
    line("当前段固定关联的局部线性分析。分量按特征尺度归一化，符号整体翻转等价。秩亏方向不提供方差。");
}
} // namespace studio
