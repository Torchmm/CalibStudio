#include "ImuNoise.hpp"
#include "vi/Allan.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString num(double x) {
    return QString::number(x, 'g', 5);
}
QString label(const J &v) {
    return QString::fromStdString(v.get<string>());
}
class AllanChart : public QWidget {
  public:
    J axis;
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#091521"));
        p.setPen(QColor("#abbccb"));
        if (!axis.contains("curve")) {
            p.drawText(rect(), Qt::AlignCenter,
                       axis.empty() ? "选择静止样本范围后计算六轴 Allan 偏差" : "外部噪声档案没有实测曲线");
            return;
        }
        vector<QPointF> points;
        double lo = 1e99, hi = -1e99;
        for (auto &row : axis.at("curve")) {
            double x = row.at("tau_s"), y = row.at("sigma");
            if (y <= 0)
                continue;
            points.emplace_back(std::log10(x), std::log10(y));
            lo = std::min(lo, points.back().y());
            hi = std::max(hi, points.back().y());
        }
        if (points.size() < 2) {
            p.drawText(rect(), Qt::AlignCenter, "正偏差点不足，无法绘制对数曲线");
            return;
        }
        lo = std::floor(lo);
        hi = std::max(lo + 1., std::ceil(hi));
        double x0 = std::floor(points.front().x()), x1 = std::max(x0 + 1., std::ceil(points.back().x()));
        QRectF area(72, 36, width() - 114, height() - 82);
        auto x = [&](double v) { return area.left() + area.width() * (v - x0) / (x1 - x0); };
        auto y = [&](double v) { return area.bottom() - area.height() * (v - lo) / (hi - lo); };
        p.drawText(14, 21, "重叠 Allan 偏差 σ    /    " + label(axis.at("unit")));
        p.drawText(width() - 154, height() - 8, "平均时间 τ   /   s");
        for (int i = int(x0); i <= int(x1); ++i) {
            p.setPen(QColor("#25394d"));
            p.drawLine(QPointF(x(i), area.top()), QPointF(x(i), area.bottom()));
            p.setPen(QColor("#a8b8c8"));
            p.drawText(QRectF(x(i) - 36, area.bottom() + 4, 72, 20), Qt::AlignCenter, num(std::pow(10., i)));
        }
        for (int i = int(lo); i <= int(hi); i += std::max(1, int((hi - lo) / 6))) {
            p.setPen(QColor("#25394d"));
            p.drawLine(QPointF(area.left(), y(i)), QPointF(area.right(), y(i)));
            p.setPen(QColor("#a8b8c8"));
            p.drawText(QRectF(2, y(i) - 10, 62, 20), Qt::AlignRight | Qt::AlignVCenter,
                       num(std::pow(10., i)));
        }
        p.setRenderHint(QPainter::Antialiasing);
        for (auto key : {"N", "K"}) {
            auto &fit = axis.at(key);
            if (fit.is_null())
                continue;
            bool white = string(key) == "N";
            QColor color(white ? "#64d8c6" : "#ffb661");
            auto ref = [&](double tau) {
                double v = fit.at("value").get<double>() * (white ? 1 / std::sqrt(tau) : std::sqrt(tau / 3));
                return QPointF(x(std::log10(tau)), y(std::log10(v)));
            };
            auto a = ref(fit.at("tau_s")[0]), b = ref(fit.at("tau_s")[1]);
            p.setPen(color);
            p.drawText(white ? width() - 410 : width() - 215, 21,
                       white ? "N    白噪声  −½" : "K    随机游走  +½");
            p.setPen(QPen(color, 2, Qt::DashLine));
            p.save();
            p.setClipRect(area);
            p.drawLine(a, b);
            p.restore();
            color.setAlpha(26);
            p.fillRect(QRectF(a.x(), area.top(), b.x() - a.x(), area.height()), color);
        }
        p.setPen(QPen(QColor("#9bcaff"), 1.5));
        p.setBrush(QColor("#091521"));
        QPolygonF curve;
        for (auto &v : points)
            curve << QPointF(x(v.x()), y(v.y()));
        p.drawPolyline(curve);
        for (auto &v : curve)
            p.drawEllipse(v, 2.6, 2.6);
    }
};
struct Completion {
    J report;
    QString error;
};
} // namespace
ImuNoise::ImuNoise(QWidget *parent, std::shared_ptr<const Channels> input, size_t selected)
    : QDialog(parent), data(std::move(input)), index(selected) {
    setWindowTitle("静止分析   /   IMU 噪声档案");
    resize(1110, 760);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 14, 16, 14);
    layout->setSpacing(10);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("静止分析");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    auto &c = data->streams.at(index);
    int n = int(c.rows.size());
    begin = new QSpinBox;
    end = new QSpinBox;
    begin->setObjectName("noiseBegin");
    end->setObjectName("noiseEnd");
    for (auto w : {begin, end}) {
        w->setRange(1, n);
        w->setMinimumWidth(112);
        connect(w, &QSpinBox::valueChanged, this, [this] { clear(); });
    }
    bar->addWidget(new QLabel("样本序号"));
    bar->addWidget(begin);
    bar->addWidget(new QLabel("至"));
    bar->addWidget(end);
    run = new QPushButton("计算 Allan 偏差");
    run->setObjectName("noiseRun");
    open = new QPushButton("重开或导入…");
    save = new QPushButton("导出档案…");
    save->setObjectName("noiseSave");
    for (auto w : {run, open, save})
        bar->addWidget(w);
    status = new QLabel;
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setStyleSheet("background:#153440;color:#93e1d8;padding:9px");
    layout->addWidget(status);
    chart = new AllanChart;
    chart->setMinimumHeight(235);
    layout->addWidget(chart, 1);
    summary = new QLabel;
    summary->setWordWrap(true);
    layout->addWidget(summary);
    axes = new QTableWidget(0, 9);
    axes->setObjectName("noiseAxes");
    axes->setHorizontalHeaderLabels(
        {"轴", "N", "拟合斜率", "区间 s", "K", "拟合斜率", "区间 s", "采样标准差", "偏置增量标准差"});
    axes->setSelectionBehavior(QAbstractItemView::SelectRows);
    axes->setSelectionMode(QAbstractItemView::SingleSelection);
    axes->setEditTriggers(QAbstractItemView::NoEditTriggers);
    axes->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    axes->verticalHeader()->hide();
    axes->verticalHeader()->setDefaultSectionSize(29);
    axes->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    for (int k : {0, 2, 3, 5, 6, 8})
        axes->horizontalHeader()->setSectionResizeMode(k, QHeaderView::ResizeToContents);
    axes->setFixedHeight(220);
    layout->addWidget(axes);
    auto units = new QLabel("N 为测量单位 / √Hz，K 为测量单位 / s / "
                            "√Hz。上方按选中轴显示拟合区间。未找到主导区时留空，系数范围见 noise.json。");
    units->setWordWrap(true);
    layout->addWidget(units);
    connect(axes, &QTableWidget::currentCellChanged, this, [this](int row) {
        auto view = static_cast<AllanChart *>(chart);
        view->axis = row < 0 ? J() : result.at("axes").at(label(result.at("axis_order")[row]).toStdString());
        view->update();
    });
    connect(run, &QPushButton::clicked, this, [this] { fit(); });
    connect(open, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "重开静止段或导入厂家、用户参数", {}, "JSON (*.json)");
        if (path.isEmpty())
            return;
        try {
            load(J::parse(bytes(fs::u8path(path.toStdString()))));
        } catch (const std::exception &e) {
            clear();
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新建噪声档案目录");
        if (path.isEmpty())
            return;
        try {
            Job token;
            saveNoise(result, fs::u8path(path.toStdString()), token);
            QMessageBox::information(this, "已保存", path + "/noise.json");
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "导出失败", QString::fromUtf8(e.what()));
        }
    });
    end->setValue(n);
    clear();
}
ImuNoise::~ImuNoise() {
    if (job)
        job->cancel = true;
}
void ImuNoise::clear() {
    axes->setRowCount(0);
    result = nullptr;
    save->setEnabled(false);
    summary->clear();
    status->setText("两端样本均计入。请选取连续、近等间距、温度稳定的六轴静止段，至少 60 秒、4096 点。");
}
void ImuNoise::load(const J &profile) {
    clear();
    if (profile.value("source", "") == "static_fit") {
        auto &c = data->streams.at(index);
        if (profile.at("channel") != c.info.at("id") || profile.at("sha256") != c.info.at("sha256"))
            throw std::invalid_argument("静止记录不匹配，请先重开原始通道");
        for (auto key : {"mapping", "gyro_scale", "accel_scale", "time_unit"})
            if (profile.at("input").at(key) != c.info.at(key))
                throw std::invalid_argument("列映射或换算单位已改变");
        auto &win = profile.at("window");
        auto first = win.at("begin").get<size_t>(), last = win.at("end").get<size_t>();
        if (first >= last || last > c.rows.size())
            throw std::invalid_argument("无效样本范围");
        begin->setValue(int(first + 1));
        end->setValue(int(last));
        fit();
    } else
        display(importNoise(profile.at("profile")));
}
void ImuNoise::fit() {
    if (job) {
        job->cancel = true;
        return;
    }
    clear();
    job = std::make_shared<Job>();
    begin->setEnabled(false);
    end->setEnabled(false);
    open->setEnabled(false);
    run->setText("取消");
    status->setText("检查静止条件并计算重叠 Allan 偏差…");
    auto watcher = new QFutureWatcher<Completion>(this);
    connect(watcher, &QFutureWatcher<Completion>::finished, this, [this, watcher] {
        auto completed = watcher->result();
        watcher->deleteLater();
        job.reset();
        begin->setEnabled(true);
        end->setEnabled(true);
        open->setEnabled(true);
        run->setText("计算 Allan 偏差");
        if (!completed.error.isEmpty())
            status->setText(completed.error);
        else
            display(std::move(completed.report));
    });
    J options = {{"begin", begin->value() - 1}, {"end", end->value()}};
    watcher->setFuture(QtConcurrent::run([token = job, input = data, i = index, options] {
        try {
            return Completion{noiseReport(input->streams.at(i), options, *token), {}};
        } catch (const Cancelled &) {
            return Completion{{}, "已取消"};
        } catch (const std::exception &e) {
            return Completion{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void ImuNoise::display(J doc) {
    result = std::move(doc);
    if (result.contains("static")) {
        auto &s = result["static"];
        auto &t = s.at("temperature_range");
        status->setText(
            QString("静止拟合    /    %1 s    ·    平均加速度模长 %2 m/s²    ·    %3    ·    %4 个系数未确定")
                .arg(num(result["window"]["duration_s"]), num(s["accel_norm"]),
                     s["scale_warning"].get<bool>() ? "请复查尺度与零偏" : "尺度粗检通过",
                     num(result["missing_coefficients"])));
        auto &u = s["up_in_sensor"];
        summary->setText(
            QString("温度范围 %1    /    测得向上方向 (%2, %3, %4)    ·    单一姿态无法确定偏航与轴系手性")
                .arg(t.is_null() ? QString("未知") : num(t[0]) + " – " + num(t[1]), num(u[0]), num(u[1]),
                     num(u[2])));
    } else
        status->setText(result["source"] == "user" ? "用户指定参数" : "厂家提供参数");
    for (auto &key : result["axis_order"]) {
        auto &axis = result["axes"].at(key.get<string>());
        QStringList cells{label(key)};
        for (auto field : {"N", "K"}) {
            auto &f = axis[field];
            cells << (f.is_null() ? "—" : num(f["value"])) << (f.contains("slope") ? num(f["slope"]) : "—")
                  << (f.contains("tau_s") ? num(f["tau_s"][0]) + " – " + num(f["tau_s"][1]) : "—");
        }
        for (auto field : {"sample_sigma", "bias_increment_sigma"})
            cells << (axis[field].is_null() ? "—" : num(axis[field]));
        int row = axes->rowCount();
        axes->insertRow(row);
        for (int k = 0; k < cells.size(); ++k)
            axes->setItem(row, k, new QTableWidgetItem(cells[k]));
    }
    axes->selectRow(0);
    save->setEnabled(true);
}
} // namespace studio
