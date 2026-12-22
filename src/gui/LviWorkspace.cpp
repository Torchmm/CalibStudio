#include "LviWorkspace.hpp"
#include "WeakModes.hpp"
#include "validation/JointChecks.hpp"
#include "lvi/MotionProjection.hpp"
#include "lvi/JointProblem.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString q(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QString number(const J &v, double scale = 1) {
    return v.is_number() ? QString::number(v.get<double>() * scale, 'f', 3) : QString("—");
}
QPixmap pixmap(const cv::Mat &v) {
    return QPixmap::fromImage(
        QImage(v.data, v.cols, v.rows, qsizetype(v.step), QImage::Format_BGR888).copy());
}
class Orbit final : public QWidget {
    QPoint last;
    double a = .38, b = .3, scale = 1;

  public:
    vector<V> points;
    Orbit() {
        setMinimumSize(245, 190);
        setToolTip("拖动旋转，滚轮缩放，双击复位");
    }
    void mousePressEvent(QMouseEvent *e) override { last = e->pos(); }
    void mouseMoveEvent(QMouseEvent *e) override {
        a += (e->pos().x() - last.x()) * .01;
        b += (e->pos().y() - last.y()) * .01;
        last = e->pos();
        update();
    }
    void mouseDoubleClickEvent(QMouseEvent *) override {
        a = .38;
        b = .3;
        scale = 1;
        update();
    }
    void wheelEvent(QWheelEvent *e) override {
        scale = std::clamp(scale * std::pow(1.0015, e->angleDelta().y()), .1, 40.);
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter painter(this);
        painter.fillRect(rect(), QColor("#0b1926"));
        painter.setPen(QColor("#203a50"));
        for (int i = -6; i <= 6; i++) {
            painter.drawLine(0, height() / 2 + i * 32, width(), height() / 2 + i * 32);
            painter.drawLine(width() / 2 + i * 32, 0, width() / 2 + i * 32, height());
        }
        auto center = QPointF(rect().center());
        double factor = scale * std::min(width(), height()) / 8.;
        for (size_t i = 0; i < points.size(); i += std::max<size_t>(1, points.size() / 12000)) {
            auto &x = points[i];
            double u = x[0] * cos(a) + x[2] * sin(a), z = x[2] * cos(a) - x[0] * sin(a);
            auto pt = center + factor * QPointF(u, x[1] * cos(b) - z * sin(b));
            painter.setPen(QPen(QColor::fromHsv(std::clamp(int(norm(x) * 18.), 20, 195), 162, 241), 2));
            painter.drawPoint(pt);
        }
        painter.setPen(QPen(QColor("#f2f6ff"), 2));
        painter.drawEllipse(center, 3, 3);
        painter.drawText(12, 21, "曝光时刻   /   相机坐标系");
    }
};
struct Result {
    std::shared_ptr<J> record;
    std::shared_ptr<lvi::ProjectionReview> view;
    QString error;
};
} // namespace
class LviWorkspace::Panel : public QWidget {
  public:
    std::shared_ptr<lvi::ProjectionReview> view;
    QPushButton *config, *open, *run, *cancel, *undo, *reset, *save, *weak, *package;
    QComboBox *segment, *camera, *mode;
    QLabel *info, *status, *metrics, *frame;
    QCheckBox *split;
    QSlider *slider;
    Canvas *image;
    Orbit *cloud;
    vector<QDoubleSpinBox *> controls;
    vector<vector<double>> undoStack;
    vector<double> previous;
    QTableWidget *rows;
    QWidget *editing;
    vector<int> sequences;
    bool loading = false;
    vector<double> current() {
        vector<double> values;
        for (auto c : controls)
            values.push_back(c->value());
        return values;
    }
    void restore(const vector<double> &v) {
        previous = v;
        for (size_t i = 0; i < v.size(); i++) {
            QSignalBlocker block(controls[i]);
            controls[i]->setValue(v[i]);
        }
    }
};
LviWorkspace::LviWorkspace(QWidget *parent) : QDialog(parent), p(new Panel), doc(std::make_shared<J>()) {
    setWindowTitle("三传感器联合    /    动态投影与复核");
    resize(1180, 840);
    auto root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->addWidget(p);
    auto layout = new QVBoxLayout(p);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("三传感器联合");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    auto button = [](QHBoxLayout *row, QString name) {
        auto b = new QPushButton(name);
        row->addWidget(b);
        return b;
    };
    p->config = button(bar, "原始配置…");
    p->run = button(bar, "联合求解…");
    p->open = button(bar, "打开结果…");
    p->weak = button(bar, "可观测性…");
    p->weak->setObjectName("lviWeak");
    p->save = button(bar, "导出当前投影…");
    p->package = button(bar, "验收包…");
    p->package->setObjectName("lviPackage");
    p->cancel = button(bar, "取消");
    p->info = new QLabel("选择同一设备的相机、雷达和 IMU 采集配置，或打开联合结果并定位原始配置。");
    p->info->setStyleSheet("background:#123342;color:#a2e6df;padding:10px");
    p->info->setWordWrap(true);
    layout->addWidget(p->info);
    auto filters = new QHBoxLayout;
    layout->addLayout(filters);
    p->segment = new QComboBox;
    p->segment->setObjectName("lviSession");
    p->camera = new QComboBox;
    p->camera->setObjectName("lviCamera");
    p->mode = new QComboBox;
    p->mode->setObjectName("lviColor");
    p->mode->addItems({"射线距离   ·   近黄远蓝", "轮廓残差   ·   低绿高红"});
    filters->addWidget(new QLabel("采集段"));
    filters->addWidget(p->segment);
    filters->addWidget(new QLabel("投影相机"));
    filters->addWidget(p->camera);
    filters->addStretch();
    filters->addWidget(p->mode);
    p->split = new QCheckBox("原图分屏");
    p->split->setChecked(true);
    filters->addWidget(p->split);
    auto views = new QSplitter;
    layout->addWidget(views, 1);
    p->image = new Canvas;
    p->image->setMinimumSize(390, 235);
    p->image->divider = .36;
    views->addWidget(p->image);
    auto right = new QWidget;
    auto stack = new QVBoxLayout(right);
    stack->setContentsMargins(4, 0, 0, 0);
    p->cloud = new Orbit;
    stack->addWidget(p->cloud, 1);
    p->metrics = new QLabel;
    p->metrics->setWordWrap(true);
    p->metrics->setTextInteractionFlags(Qt::TextSelectableByMouse);
    p->metrics->setMinimumHeight(70);
    stack->addWidget(p->metrics);
    views->addWidget(right);
    views->setSizes({790, 360});
    p->slider = new QSlider(Qt::Horizontal);
    p->slider->setObjectName("lviFrame");
    p->slider->setTracking(false);
    auto time = new QHBoxLayout;
    layout->addLayout(time);
    p->frame = new QLabel;
    time->addWidget(p->frame);
    time->addWidget(p->slider, 1);
    p->editing = new QWidget;
    auto row = new QHBoxLayout(p->editing);
    row->setContentsMargins(0, 0, 0, 0);
    row->addWidget(new QLabel("手动试算"));
    for (QString label : {"Rx°", "Ry°", "Rz°", "X mm", "Y mm", "Z mm", "δL ms", "δC ms"}) {
        auto c = new QDoubleSpinBox;
        int i = int(p->controls.size());
        double limit = i < 3 ? 15 : i < 6 ? 200 : 50;
        c->setRange(-limit, limit);
        c->setDecimals(2);
        c->setSingleStep(i < 3 ? .1 : i < 6 ? 1 : .25);
        c->setKeyboardTracking(false);
        c->setObjectName("lviTrial" + QString::number(i));
        c->setToolTip("在 IMU 坐标系左乘雷达安装增量，时差单独相加");
        row->addWidget(new QLabel(label));
        row->addWidget(c, 1);
        p->controls.push_back(c);
        connect(c, &QDoubleSpinBox::valueChanged, this, [this] {
            p->undoStack.push_back(p->previous);
            p->previous = p->current();
            project();
        });
    }
    p->previous = p->current();
    p->undo = button(row, "撤销");
    p->undo->setObjectName("lviUndo");
    p->reset = button(row, "复位");
    p->reset->setObjectName("lviReset");
    auto scroll = new QScrollArea;
    scroll->setWidget(p->editing);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setFixedHeight(60);
    layout->addWidget(scroll);
    p->rows = new QTableWidget(0, 7);
    p->rows->setHorizontalHeaderLabels(
        {"相机", "来源", "时差 ms", "拟合角点", "复核 px", "雷达 → 相机平移 mm", "状态"});
    p->rows->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    p->rows->horizontalHeader()->setSectionResizeMode(5, QHeaderView::ResizeToContents);
    p->rows->verticalHeader()->hide();
    p->rows->setSelectionBehavior(QAbstractItemView::SelectRows);
    p->rows->setEditTriggers(QAbstractItemView::NoEditTriggers);
    p->rows->setMaximumHeight(157);
    layout->addWidget(p->rows);
    p->status = new QLabel("未加载联合记录");
    p->status->setWordWrap(true);
    p->status->setObjectName("lviStatus");
    layout->addWidget(p->status);
    connect(p->config, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "原始联合配置", {}, "JSON (*.json)");
        if (!path.isEmpty())
            configure(path);
    });
    connect(p->open, &QPushButton::clicked, this, [this] {
        auto result = QFileDialog::getOpenFileName(this, "打开联合结果", {}, "joint.json (joint.json)");
        if (result.isEmpty())
            return;
        auto cfg =
            QFileDialog::getOpenFileName(this, "定位原始配置，用于读取图像与扫描", source, "JSON (*.json)");
        if (!cfg.isEmpty())
            reopen(result, cfg);
    });
    connect(p->run, &QPushButton::clicked, this, [this] {
        auto dest = QFileDialog::getSaveFileName(this, "新联合结果目录", "joint-run");
        if (!dest.isEmpty())
            solveTo(dest);
    });
    connect(p->cancel, &QPushButton::clicked, this, [this] {
        if (token)
            token->cancel = true;
    });
    connect(p->segment, &QComboBox::currentIndexChanged, this, [this] {
        if (!p->loading)
            segmentChanged();
    });
    connect(p->camera, &QComboBox::currentIndexChanged, this, [this] {
        if (!p->loading)
            cameraChanged();
    });
    connect(p->mode, &QComboBox::currentIndexChanged, this, [this] { project(); });
    connect(p->split, &QCheckBox::toggled, this, [this] {
        if (p->view) {
            p->image->split = p->split->isChecked();
            p->image->base = pixmap(p->image->split ? p->view->image : p->view->overlay);
            p->image->viewport()->update();
        }
    });
    connect(p->slider, &QSlider::valueChanged, this, [this] {
        if (!p->loading)
            project();
    });
    connect(p->undo, &QPushButton::clicked, this, [this] {
        if (!p->undoStack.empty()) {
            p->restore(p->undoStack.back());
            p->undoStack.pop_back();
            project();
        }
    });
    connect(p->reset, &QPushButton::clicked, this, [this] {
        p->undoStack.clear();
        p->restore(vector<double>(8));
        project();
    });
    connect(p->rows, &QTableWidget::cellClicked, this, [this](int i, int) {
        auto id = p->rows->item(i, 0)->text();
        int n = p->camera->findText(id);
        if (n >= 0)
            p->camera->setCurrentIndex(n);
        else
            p->status->setText("该路为机架派生，未使用原图，无法独立投影。");
    });
    connect(p->package, &QPushButton::clicked, this, [this] {
        QMessageBox options(QMessageBox::Question, "联合验收",
                            "选择当前采集段的复核范围。可另附静态靶标、跨次采集和三组消融的索引文件。",
                            QMessageBox::Cancel, this);
        auto local = options.addButton("仅当前记录", QMessageBox::AcceptRole);
        auto extra = options.addButton("添加独立证据…", QMessageBox::ActionRole);
        options.exec();
        QString evidence;
        if (options.clickedButton() == extra) {
            evidence = QFileDialog::getOpenFileName(this, "选择验收索引", {}, "JSON (*.json)");
            if (evidence.isEmpty())
                return;
        } else if (options.clickedButton() != local)
            return;
        auto dest = QFileDialog::getSaveFileName(this, "验收包新目录（含留出图像）", "joint-review");
        if (!dest.isEmpty())
            packageTo(dest, evidence);
    });
    connect(p->weak, &QPushButton::clicked, this, [this] {
        auto &s = lvi::session(*doc, p->segment->currentIndex());
        try {
            auto dialog = new WeakModes(s.at("observability"), doc->value("resampling", J(nullptr)), this);
            dialog->setAttribute(Qt::WA_DeleteOnClose);
            dialog->open();
        } catch (const std::exception &e) {
            p->status->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(p->save, &QPushButton::clicked, this, [this] {
        auto dest = QFileDialog::getSaveFileName(this, "导出当前投影到新目录", "projection");
        if (dest.isEmpty() || !p->view)
            return;
        try {
            Job job;
            lvi::writeProjection(*p->view, fs::u8path(dest.toStdString()), job);
            p->status->setText("已保存投影和点序表    " + dest);
        } catch (const std::exception &e) {
            p->status->setText(QString::fromUtf8(e.what()));
        }
    });
    refresh();
}
LviWorkspace::~LviWorkspace() {
    if (token)
        token->cancel = true;
}
const J &LviWorkspace::review() const {
    static const J empty;
    return p->view ? p->view->data : empty;
}
void LviWorkspace::refresh() {
    bool free = !token, ready = free && !doc->empty();
    p->config->setEnabled(free);
    p->open->setEnabled(free);
    p->run->setEnabled(free && !source.isEmpty());
    p->cancel->setVisible(!free);
    p->save->setEnabled(ready && bool(p->view));
    bool measured = ready && p->segment->currentIndex() >= 0 &&
                    lvi::session(*doc, p->segment->currentIndex()).contains("observability");
    p->weak->setEnabled(measured);
    p->package->setEnabled(ready && p->segment->currentIndex() >= 0 &&
                           lvi::session(*doc, p->segment->currentIndex()).at("joint") == true);
    p->weak->setToolTip(measured ? "查看仅数据和加入先验后的条件谱" : "请用新版本重算完整联合结果");
    for (auto c : {p->segment, p->camera, p->mode})
        c->setEnabled(ready);
    p->editing->setEnabled(ready);
    p->slider->setEnabled(ready);
    p->rows->setEnabled(ready);
    p->undo->setEnabled(!p->undoStack.empty());
}
void LviWorkspace::configure(QString path) {
    if (token)
        return;
    try {
        auto cfg = J::parse(bytes(fs::u8path(path.toStdString())));
        string mode = cfg.at("mode");
        if (mode != "board" && mode != "natural" && mode != "sessions")
            throw std::invalid_argument("需要原始联合配置");
        source = path;
        doc = std::make_shared<J>();
        p->view.reset();
        p->loading = true;
        p->camera->clear();
        p->segment->clear();
        p->rows->setRowCount(0);
        p->loading = false;
        p->cloud->points.clear();
        p->cloud->update();
        p->image->base = QPixmap();
        p->image->other = QPixmap();
        p->image->viewport()->update();
        p->metrics->clear();
        p->frame->clear();
        p->info->setText(mode == "board"     ? "固定靶    ·    待联合求解"
                         : mode == "natural" ? "自然特征    ·    待联合求解"
                                             : "跨段共享安装    ·    待联合求解");
        p->status->setText(path);
    } catch (const std::exception &e) {
        p->status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void LviWorkspace::reopen(QString result, QString config) {
    if (token)
        return;
    try {
        auto r = std::make_shared<J>(lvi::read(fs::u8path(result.toStdString()).parent_path()));
        auto &first = lvi::session(*r, 0);
        if (!first.contains("cameras"))
            throw std::invalid_argument("需要包含逐路来源的联合解");
        source = config;
        doc = std::move(r);
        loadReport();
    } catch (const std::exception &e) {
        p->loading = false;
        p->status->setText(QString::fromUtf8(e.what()));
        refresh();
    }
}
void LviWorkspace::packageTo(QString dest, QString evidence) {
    if (token || doc->empty() || source.isEmpty() || dest.isEmpty())
        return;
    token = std::make_shared<Job>();
    refresh();
    p->status->setText("复算留出观测并核对验收包…");
    auto w = new QFutureWatcher<Result>(this);
    connect(w, &QFutureWatcher<Result>::finished, this, [this, w, dest] {
        auto result = w->result();
        w->deleteLater();
        token.reset();
        refresh();
        if (!result.record) {
            p->status->setText(result.error);
            return;
        }
        auto &r = *result.record;
        p->status->setText(
            QString("已回读 %1 路双侧留出投影    ·    %2 项待复核    ·    未独立验收    ·    %3")
                .arg(r.at("projections").size())
                .arg(r.at("blockers").size())
                .arg(dest));
    });
    w->setFuture(QtConcurrent::run([job = token, run = doc, segment = p->segment->currentIndex(),
                                    cfg = fs::absolute(fs::u8path(source.toStdString())), dest, evidence] {
        try {
            auto file = fs::u8path(evidence.toStdString());
            J o = evidence.isEmpty() ? J::object() : J::parse(bytes(file));
            if (o.contains("segment") && o.at("segment") != segment)
                throw std::invalid_argument("验收索引与当前采集段不同");
            o["source"] = cfg.u8string();
            o["segment"] = segment;
            auto data = lvi::pack(*run, o, file.parent_path(), fs::u8path(dest.toStdString()), *job);
            return Result{std::make_shared<J>(std::move(data)), {}, {}};
        } catch (const Cancelled &) {
            return Result{{}, {}, "已取消"};
        } catch (const std::exception &e) {
            return Result{{}, {}, QString::fromUtf8(e.what())};
        }
    }));
}
void LviWorkspace::solveTo(QString path) {
    if (token || source.isEmpty())
        return;
    token = std::make_shared<Job>();
    refresh();
    p->status->setText("正在检测图像、配准扫描、构建共同轨迹和求解…");
    auto watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher] {
        auto r = watcher->result();
        watcher->deleteLater();
        token.reset();
        if (!r.record) {
            p->status->setText(r.error);
            refresh();
            return;
        }
        doc = std::move(r.record);
        loadReport();
    });
    watcher->setFuture(QtConcurrent::run(
        [job = token, cfg = fs::u8path(source.toStdString()), dest = fs::u8path(path.toStdString())] {
            try {
                auto out = std::make_shared<J>(lvi::solve(J::parse(bytes(cfg)), cfg.parent_path(), *job));
                lvi::save(*out, dest, *job);
                return Result{out, {}, {}};
            } catch (const Cancelled &) {
                return Result{{}, {}, "已取消"};
            } catch (const std::exception &e) {
                return Result{{}, {}, QString::fromUtf8(e.what())};
            }
        }));
}
void LviWorkspace::loadReport() {
    p->undoStack.clear();
    p->restore(vector<double>(8));
    p->view.reset();
    p->loading = true;
    p->segment->clear();
    if (doc->contains("sessions"))
        for (auto &s : doc->at("sessions"))
            p->segment->addItem(q(s.at("session")));
    else
        p->segment->addItem(q(doc->at("session")));
    p->loading = false;
    segmentChanged();
}
void LviWorkspace::segmentChanged() {
    auto &s = lvi::session(*doc, p->segment->currentIndex());
    p->loading = true;
    p->camera->clear();
    auto &channels = s.at("cameras");
    p->rows->setRowCount(int(channels.size()));
    int row = 0;
    for (auto &[id, ch] : channels.items()) {
        bool direct = ch.at("direct");
        auto name = QString::fromStdString(id);
        if (direct)
            p->camera->addItem(name);
        auto &m = ch.at("T_C_L");
        auto t = QString("%1    %2    %3")
                     .arg(number(m[0][3], 1000), number(m[1][3], 1000), number(m[2][3], 1000));
        QStringList cells{name,
                          direct ? "直接观测" : "机架派生",
                          number(ch.at("delta_ms")),
                          number(ch.at("fit_points")).section('.', 0, 0),
                          number(ch.at("holdout_rms_px")),
                          t,
                          !direct                               ? "无独立复核"
                          : ch.at("holdout_rms_px").is_number() ? "有留出"
                                                                : "待复核"};
        for (int j = 0; j < cells.size(); j++)
            p->rows->setItem(row, j, new QTableWidgetItem(cells[j]));
        row++;
    }
    p->camera->setCurrentText(q(s.at("reference")));
    auto &info = s.at("information");
    p->info->setText(QString("%1    ·    直接 %2 / %3    ·    共享控制量 %4    ·    条件秩 %5 / %6    ·    "
                             "留出点面 %7 mm    ·    %8")
                         .arg(s.at("joint") == true
                                  ? (s.at("world") == "board" ? "固定靶联合" : "自然特征联合")
                                  : "消融或状态断开")
                         .arg(s.at("direct_count").get<int>())
                         .arg(channels.size())
                         .arg(s.at("graph").at("shared_controls").get<int>())
                         .arg(info.at("rank").get<int>())
                         .arg(info.at("dimension").get<int>())
                         .arg(number(s.at("holdout").at("after_rms_m"), 1000),
                              s.at("usable") == true ? "收敛，未独立验收" : "请复核收敛与约束"));
    p->loading = false;
    cameraChanged();
}
void LviWorkspace::cameraChanged() {
    p->loading = true;
    p->sequences.clear();
    auto &s = lvi::session(*doc, p->segment->currentIndex());
    auto &v = s.at("initializer").at("visual");
    string id = p->camera->currentText().toStdString();
    if (s.at("reference") == id)
        for (auto &f : v.at("timing").at("frames"))
            p->sequences.push_back(f.at("sequence"));
    else if (v.contains("rig"))
        for (auto &m : v.at("rig").at("members"))
            if (m.at("id") == id && m.contains("frames"))
                for (auto &f : m.at("frames"))
                    p->sequences.push_back(f.at("sequence"));
    p->slider->setRange(0, std::max(0, int(p->sequences.size()) - 1));
    p->slider->setValue(int(p->sequences.size() / 2));
    p->loading = false;
    project();
}
void LviWorkspace::project() {
    if (token || p->loading || doc->empty())
        return;
    p->view.reset();
    p->metrics->clear();
    p->image->base = QPixmap();
    p->image->other = QPixmap();
    p->image->viewport()->update();
    p->cloud->points.clear();
    p->cloud->update();
    if (p->sequences.empty()) {
        p->status->setText("没有直接图像数据，无法投影");
        refresh();
        return;
    }
    int seq = p->sequences.at(p->slider->value());
    auto v = p->current();
    J o = {{"source", source.toStdString()},
           {"segment", p->segment->currentIndex()},
           {"camera_id", p->camera->currentText().toStdString()},
           {"sequence", seq},
           {"rotation_deg", {v[0], v[1], v[2]}},
           {"translation_mm", {v[3], v[4], v[5]}},
           {"laser_ms_add", v[6]},
           {"camera_ms_add", v[7]},
           {"color", p->mode->currentIndex() ? "residual" : "depth"}};
    p->frame->setText(QString("图像  %1").arg(seq));
    p->status->setText("按发射和曝光时刻重投影…");
    token = std::make_shared<Job>();
    refresh();
    auto watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher] {
        auto r = watcher->result();
        watcher->deleteLater();
        token.reset();
        p->view = r.view;
        refresh();
        if (!r.view) {
            p->status->setText(r.error);
            return;
        }
        auto &s = r.view->data;
        p->cloud->points = std::move(r.view->points);
        p->cloud->update();
        p->image->split = p->split->isChecked();
        p->image->other = pixmap(r.view->overlay);
        p->image->base = p->image->split ? pixmap(r.view->image) : p->image->other;
        p->image->sc.setSceneRect(p->image->base.rect());
        p->image->fit();
        p->image->viewport()->update();
        auto &stats = s.at("stats");
        p->metrics->setText(QString("可见 %1 / %2 点    ·    遮挡 %3 点\nδL  %4 ms    ·    δC  %5 ms\n速度 "
                                    "%6 m/s    ·    轮廓 %7 px")
                                .arg(stats.at("visible").get<int>())
                                .arg(stats.at("raw_points").get<int>())
                                .arg(stats.at("occluded").get<int>())
                                .arg(number(s.at("laser_ms")), number(s.at("camera_ms")),
                                     number(s.at("speed_m_s")), number(s.at("edge_rms_px"))));
        p->status->setText(
            QString("%1   ·   图像 %2   ·   扫描 %3   %4   ·   %5   ·   旋转点云或拖动分屏线，双击复位")
                .arg(s.at("manual") == true ? "手动试算，未写回" : "原始解",
                     s.at("held_camera") == true ? "留出" : "非留出", q(s.at("scan")),
                     s.at("held_scan") == true ? "留出" : "非留出",
                     s.at("edge_rms_px").is_null() ? "无足够轮廓对应" : "轮廓仅供诊断"));
    });
    watcher->setFuture(QtConcurrent::run([job = token, data = doc, o] {
        try {
            return Result{{}, std::make_shared<lvi::ProjectionReview>(lvi::project(*data, o, {}, *job)), {}};
        } catch (const Cancelled &) {
            return Result{{}, {}, "已取消"};
        } catch (const std::exception &e) {
            return Result{{}, {}, QString::fromUtf8(e.what())};
        }
    }));
}
} // namespace studio
