#include "LcWorkspace.hpp"
#include "validation/LcChecks.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString number(const J &x) {
    return x.is_number() ? QString::number(x.get<double>(), 'f', 2) : QString("—");
}
QString str(const J &x) {
    return QString::fromStdString(x.get<string>());
}
struct Result {
    J data;
    QString error;
};
} // namespace
LcWorkspace::LcWorkspace(QWidget *parent) : QDialog(parent) {
    resize(1250, 745);
    setWindowTitle("雷达与相机    /    静态空间标定");
    auto layout = new QVBoxLayout(this);
    auto toolbar = new QHBoxLayout;
    layout->addLayout(toolbar);
    auto title = new QLabel("静态空间标定");
    title->setObjectName("brand");
    toolbar->addWidget(title);
    toolbar->addStretch();
    load = new QPushButton("打开配置 / 提取记录 / 复核结果…");
    toolbar->addWidget(load);
    run = new QPushButton("求解并复核…");
    toolbar->addWidget(run);
    cancel = new QPushButton("取消");
    toolbar->addWidget(cancel);
    summary = new QLabel("选择静态多姿态配置或已确认的提取记录。求解和留出使用不同姿态。");
    summary->setStyleSheet("background:#143443;color:#94e4dc;padding:12px");
    summary->setWordWrap(true);
    layout->addWidget(summary);
    auto split = new QSplitter;
    layout->addWidget(split, 1);
    poses = new QTableWidget(0, 5);
    poses->setObjectName("lcPoses");
    poses->setHorizontalHeaderLabels({"姿态", "集合", "可见点", "RMS mm", "轮廓 px"});
    poses->setSelectionBehavior(QTableWidget::SelectRows);
    poses->setSelectionMode(QTableWidget::SingleSelection);
    poses->setEditTriggers(QTableWidget::NoEditTriggers);
    poses->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    poses->verticalHeader()->hide();
    poses->setShowGrid(false);
    poses->setAlternatingRowColors(true);
    poses->setMinimumWidth(400);
    split->addWidget(poses);
    auto right = new QWidget;
    auto panel = new QVBoxLayout(right);
    panel->setContentsMargins(4, 0, 0, 0);
    panel->addWidget(new QLabel(
        "橙色  板面回波     ·     紫色  图像板边     ·     青绿  其余可见点    /    滚轮缩放，双击复位"));
    canvas = new Canvas;
    canvas->setObjectName("lcRaster");
    panel->addWidget(canvas, 1);
    details = new QLabel;
    details->setWordWrap(true);
    details->setMinimumHeight(38);
    panel->addWidget(details);
    auto strip = new QHBoxLayout;
    panel->addLayout(strip);
    direction = new QComboBox;
    direction->setObjectName("lcDirection");
    direction->addItems({"雷达 → 相机   T_C_L", "相机 → 雷达   T_L_C"});
    strip->addWidget(direction);
    matrix = new QLabel;
    matrix->setObjectName("lcMatrix");
    matrix->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    matrix->setTextInteractionFlags(Qt::TextSelectableByMouse);
    strip->addWidget(matrix, 1);
    split->addWidget(right);
    split->setSizes({425, 800});
    status = new QLabel("静态配对不估计时差。");
    status->setWordWrap(true);
    layout->addWidget(status);
    connect(load, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "打开配置或 lc.json", {}, "JSON (*.json)");
        if (!path.isEmpty())
            open(path);
    });
    connect(run, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新结果目录", "lc-result");
        if (!path.isEmpty())
            solveTo(path);
    });
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (token)
            token->cancel = true;
    });
    connect(poses, &QTableWidget::itemSelectionChanged, this, [this] { inspect(); });
    connect(direction, &QComboBox::currentIndexChanged, this, [this] { inspect(); });
    refresh();
}
LcWorkspace::~LcWorkspace() {
    if (token)
        token->cancel = true;
}
void LcWorkspace::refresh() {
    cancel->setVisible(bool(token));
    run->setEnabled(!token && !input.empty());
    load->setEnabled(!token);
    poses->setEnabled(!token && !doc.empty());
    direction->setEnabled(poses->isEnabled());
}
void LcWorkspace::open(QString path) {
    if (token)
        return;
    try {
        auto file = fs::u8path(path.toStdString());
        auto cfg = J::parse(bytes(file));
        auto task = cfg.value("task", "");
        if (task == "lc_check") {
            auto checked = lc::readCheck(file.parent_path());
            dir = file.parent_path();
            doc = std::move(checked);
            input = J();
            display();
        } else {
            if (task == "lc_extract")
                cfg = lc::load(file.parent_path());
            else if (!cfg.contains("groups") || !cfg.contains("target") || !cfg.contains("profile"))
                throw std::invalid_argument("需要配置、提取记录或复核结果");
            base = file.parent_path();
            input = std::move(cfg);
            doc = J();
            poses->setRowCount(0);
            details->clear();
            matrix->clear();
            canvas->base = {};
            canvas->viewport()->update();
            summary->setText(
                QString("已载入 %1 组   ·   %2")
                    .arg(input.at("groups").size())
                    .arg(task == "lc_extract" ? "已提取，保留手工选择" : "将从原图与整帧点云提取"));
            status->setText(path);
        }
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void LcWorkspace::solveTo(QString path) {
    if (input.empty() || token)
        return;
    auto dest = fs::u8path(path.toStdString());
    token = std::make_shared<Job>();
    refresh();
    status->setText("正在计算外参、过滤遮挡并复核留出姿态…");
    auto w = new QFutureWatcher<Result>(this);
    connect(w, &QFutureWatcher<Result>::finished, this, [this, w, dest] {
        auto r = w->result();
        w->deleteLater();
        token.reset();
        if (!r.error.isEmpty())
            status->setText(r.error);
        else {
            dir = dest;
            doc = std::move(r.data);
            display();
        }
        refresh();
    });
    w->setFuture(QtConcurrent::run([data = input, root = base, dest, job = token] {
        try {
            auto d = data.value("task", "") == "lc_extract" ? data : lc::extract(data, root, *job);
            auto s = lc::solve(d, *job);
            return Result{lc::check(d, s, dest, *job), {}};
        } catch (const Cancelled &) {
            return Result{{}, "已取消"};
        } catch (const std::exception &e) {
            return Result{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void LcWorkspace::display() {
    auto &hold = doc.at("holdout");
    summary->setText(QString("求解 %1 组   ·   留出 %2 组   |   留出点面 RMS   %3 mm   ·   轮廓中位数   %4 "
                             "px   ·   P95   %5 px   |   %6")
                         .arg(doc.at("fit_ids").size())
                         .arg(doc.at("holdout_ids").size())
                         .arg(number(hold.at("point_plane_mm").at("rms")),
                              number(hold.at("outline_px").at("median")),
                              number(hold.at("outline_px").at("p95")),
                              doc.at("assisted") == true ? "人工辅助" : "自动提取"));
    int first = -1;
    {
        QSignalBlocker lock(poses);
        poses->setRowCount(0);
        for (auto &g : doc.at("groups")) {
            int i = poses->rowCount();
            poses->insertRow(i);
            if (first < 0 && g.at("status") == "held_out")
                first = i;
            auto &e = g.at("point_plane_mm");
            QStringList row{str(g.at("id")),
                            g.at("status") == "rejected" ? "已剔除"
                            : !g.contains("overlay")     ? "未计分"
                            : g.at("split") == "fit"     ? "求解"
                                                         : "留出",
                            QString::number(e.at("count").get<int>()), number(e.at("rms")),
                            number(g.at("outline_px").at("median"))};
            for (int j = 0; j < 5; j++) {
                auto item = new QTableWidgetItem(row[j]);
                item->setTextAlignment(Qt::AlignCenter);
                item->setToolTip(str(g.at("status")));
                if (g.at("status") == "rejected" || !g.contains("overlay"))
                    item->setForeground(QColor("#eab363"));
                poses->setItem(i, j, item);
            }
        }
    }
    auto &s = doc.at("surface");
    status->setText(QString("未完成设备验收   ·   静态时差未估   ·   平移单位 m   ·   条件数 %1   ·   板厚 "
                            "%2 mm   ·   反射面偏移 %3 mm   ·   %4")
                        .arg(number(doc.at("condition")), number(s.at("thickness_mm")),
                             number(s.at("signed_offset_mm")),
                             s.at("inconsistent") == true     ? "偏移诊断异常"
                             : s.at("thickness_mm").is_null() ? "同面假设，需测量"
                                                              : "请核对实测值"));
    poses->setEnabled(true);
    poses->selectRow(first < 0 ? 0 : first);
    poses->scrollToItem(poses->currentItem(), QAbstractItemView::PositionAtCenter);
    inspect();
}
void LcWorkspace::inspect() {
    int i = poses->currentRow();
    if (i < 0 || doc.empty())
        return;
    auto &g = doc.at("groups").at(i);
    QStringList rows;
    for (auto &r : doc.at(direction->currentIndex() ? "T_L_C" : "T_C_L")) {
        QString line;
        for (auto &v : r)
            line += QString("%1 ").arg(v.get<double>(), 11, 'f', 6);
        rows << line;
    }
    matrix->setText(rows.join("\n"));
    canvas->base = {};
    canvas->viewport()->update();
    if (!g.contains("overlay")) {
        details->setText("未计分    ·    " + str(g.at("status")));
        return;
    }
    auto &v = g.at("visibility");
    details->setText(QString("%1   ·   %2   ·   原始 %3   ·   遮挡 %4   ·   域外 %5   ·   越界 %6   ·   %7")
                         .arg(str(g.at("id")), g.at("status") == "held_out"   ? "留出复核"
                                               : g.at("status") == "used"     ? "参与求解"
                                               : g.at("status") == "rejected" ? "已剔除"
                                                                              : "未见靶标")
                         .arg(v.at("input").get<int>())
                         .arg(v.at("occluded").get<int>())
                         .arg(v.at("invalid_domain").get<int>())
                         .arg(v.at("out_of_bounds").get<int>())
                         .arg(g.at("assisted") == true ? "人工辅助" : "自动"));
    try {
        auto name = g.at("overlay").get<string>();
        auto data = bytes(dir / fs::u8path(name));
        if (digest(data) != doc.at("files").at(name) ||
            !canvas->base.loadFromData(reinterpret_cast<const uchar *>(data.data()), data.size()))
            throw std::invalid_argument("投影图已损坏");
        canvas->sc.setSceneRect(canvas->base.rect());
        canvas->fit();
        canvas->viewport()->update();
    } catch (const std::exception &e) {
        details->setText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
