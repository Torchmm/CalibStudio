#include "Timeline.hpp"
#include "ImuNoise.hpp"
#include "LagPlot.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString events(unsigned f) {
    const QStringList names = {"重复", "乱序", "空洞", "停采", "疑似重启", "主机批量", "饱和", "主机回跳"};
    QStringList s;
    for (int i = 0; i < names.size(); ++i)
        if (f & (1u << i))
            s << names[i];
    return s.join(" · ");
}
QString value(double x) {
    return QString::number(x, 'g', 7);
}
class RowModel : public QAbstractTableModel {
    const ImuChannel &stream;
    const QStringList headers = {"源行",   "段",     "采样时刻 ns", "间隔 ms", "异常",       "ωx",
                                 "ωy",     "ωz",     "ax",          "ay",      "az",         "视觉 x",
                                 "视觉 y", "视觉 z", "温度",        "状态",    "主机时刻 ns"};

  public:
    RowModel(const ImuChannel &c, QObject *parent) : QAbstractTableModel(parent), stream(c) {}
    int rowCount(const QModelIndex &parent = {}) const override {
        return parent.isValid() ? 0 : int(stream.rows.size());
    }
    int columnCount(const QModelIndex &parent = {}) const override {
        return parent.isValid() ? 0 : headers.size();
    }
    QVariant headerData(int index, Qt::Orientation o, int role) const override {
        if (o == Qt::Horizontal && role == Qt::DisplayRole)
            return headers.at(index);
        return {};
    }
    QVariant data(const QModelIndex &idx, int role) const override {
        if (!idx.isValid())
            return {};
        auto &r = stream.rows.at(idx.row());
        int k = idx.column();
        if (role == Qt::ForegroundRole && r.flags)
            return QColor("#ffbc70");
        if (role != Qt::DisplayRole && role != Qt::ToolTipRole)
            return {};
        switch (k) {
        case 0:
            return QString::number(r.line);
        case 1:
            return QString::number(r.segment + 1);
        case 2:
            return QString::number(r.time);
        case 3:
            return idx.row() ? value(subtractNs(r.time, stream.rows[idx.row() - 1].time) * 1e-6)
                             : QString("—");
        case 4:
            return events(r.flags);
        case 14:
            return r.temperature ? value(*r.temperature) : QString();
        case 15:
            return QString::fromStdString(r.status);
        case 16:
            return r.host ? QString::number(*r.host) : QString();
        default:
            if (k < 8)
                return value(r.gyro[k - 5]);
            if (k < 11 && stream.acceleration)
                return value(r.accel[k - 8]);
            if (k >= 11 && stream.paired)
                return value(r.visual[k - 11]);
            return {};
        }
    }
};
class RatePlot : public QWidget {
  public:
    QTableView *table;
    int chosen = 0;
    struct Bin {
        double lo = 0, hi = 0;
        bool event = false;
    };
    QVector<Bin> bins;
    double maxY = 0;
    void assign(const ImuChannel &c) {
        bins.clear();
        maxY = 0;
        size_t n = std::min<size_t>(2048, c.rows.size());
        for (size_t j = 0; j < n; ++j) {
            Bin v{std::numeric_limits<double>::max(), 0, false};
            for (size_t k = j * c.rows.size() / n; k < (j + 1) * c.rows.size() / n; ++k) {
                auto &r = c.rows[k];
                double x = std::hypot(r.gyro[0], r.gyro[1], r.gyro[2]);
                v.lo = std::min(v.lo, x);
                v.hi = std::max(v.hi, x);
                v.event |= r.flags != 0;
            }
            maxY = std::max(maxY, v.hi);
            bins.push_back(v);
        }
        update();
    }
    void mousePressEvent(QMouseEvent *e) override {
        if (!table->model())
            return;
        int n = table->model()->rowCount();
        int k = std::clamp(int((e->position().x() - 12) / (width() - 24) * n), 0, n - 1);
        table->selectRow(k);
        table->scrollTo(table->model()->index(k, 0), QAbstractItemView::PositionAtCenter);
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#091521"));
        p.setPen(QColor("#a7bbcb"));
        if (bins.isEmpty()) {
            p.drawText(rect(), Qt::AlignCenter, "打开 IMU 或配对角速度 CSV，或载入多通道 JSON 清单");
            return;
        }
        p.drawText(12, 20,
                   "角速度模长    0 – " + value(maxY) +
                       " rad/s     ·     横轴为原始采样顺序     ·     点击定位到源行");
        const int top = 32, h = height() - top - 12;
        for (int y = 0; y <= 4; ++y) {
            p.setPen(QColor("#203548"));
            p.drawLine(12, top + y * h / 4, width() - 12, top + y * h / 4);
        }
        QPointF last;
        for (int j = 0; j < bins.size(); ++j) {
            auto b = bins[j];
            double x = 12 + (width() - 24.) * (j + .5) / bins.size();
            if (b.event) {
                p.setPen(QColor("#ed9b52"));
                p.drawLine(QPointF(x, top), QPointF(x, top + h));
            }
            p.setPen(QPen(QColor("#4ad0c5"), 1.4));
            auto y = [&](double v) { return top + h - (maxY > 0 ? v / maxY * h : 0); };
            QPointF cur(x, y(b.hi));
            if (j)
                p.drawLine(last, cur);
            last = {x, y(b.lo)};
            p.drawLine(cur, last);
        }
        int n = table->model()->rowCount();
        double x = 12 + (width() - 24.) * (chosen + .5) / n;
        p.setPen(Qt::white);
        p.drawLine(QPointF(x, top), QPointF(x, top + h));
    }
};
struct Result {
    std::shared_ptr<Channels> channels;
    QString error;
};
J csvSpec(QWidget *parent, const QString &path) {
    QDialog dlg(parent);
    dlg.setWindowTitle("IMU 输入  /  列映射与单位");
    dlg.resize(720, 540);
    auto box = new QVBoxLayout(&dlg);
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly))
        throw std::runtime_error("cannot read input");
    auto head = new QPlainTextEdit;
    head->setReadOnly(true);
    for (int i = 0; i < 4 && !f.atEnd(); ++i)
        head->appendPlainText(QString::fromUtf8(f.readLine(2048)).trimmed());
    box->addWidget(head);
    auto form = new QFormLayout;
    box->addLayout(form);
    auto choice = [&](QString title, QStringList options) {
        auto w = new QComboBox;
        w->addItems(options);
        form->addRow(title, w);
        return w;
    };
    auto delimiter = choice("分隔符", {"逗号", "分号", "制表符", "竖线"});
    auto header = choice("第一行", {"列名", "数据"});
    auto time = choice("时间单位", {"按标准列名", "ns", "us", "ms", "s"});
    auto gyro = choice("陀螺与视觉角速度", {"rad/s", "deg/s"});
    auto accel = choice("加速度", {"m/s2", "g"});
    auto mapping = new QLineEdit;
    mapping->setPlaceholderText("标准表留空，或 stamp=time,gx=wx,gy=wy,gz=wz");
    form->addRow("列映射", mapping);
    auto note =
        new QLabel("角色为 stamp、gx/gy/gz、ax/ay/az、vx/vy/vz、host_ns、temperature、status。无表头时填从 0 "
                   "开始的列号。");
    note->setWordWrap(true);
    box->addWidget(note);
    auto limits = new QHBoxLayout;
    QList<QLineEdit *> fields;
    for (auto placeholder : {"期望频率 Hz", "陀螺量程", "加速度量程"}) {
        auto w = new QLineEdit;
        w->setPlaceholderText(placeholder);
        limits->addWidget(w);
        fields << w;
    }
    form->addRow("可选，按输入单位", limits);
    auto buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    box->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (!dlg.exec())
        return nullptr;
    J s = {{"id", QFileInfo(path).completeBaseName().toStdString()},
           {"path", QFileInfo(path).fileName().toStdString()},
           {"separator", string(1, ",;\t|"[delimiter->currentIndex()])},
           {"header", header->currentIndex() == 0},
           {"gyro_unit", gyro->currentText().toStdString()},
           {"accel_unit", accel->currentText().toStdString()}};
    if (time->currentIndex())
        s["time_unit"] = time->currentText().toStdString();
    for (auto tok : mapping->text().split(',', Qt::SkipEmptyParts)) {
        auto pair = tok.split('=');
        if (pair.size() != 2)
            throw std::invalid_argument("列映射应为 角色=列名 或 角色=列号");
        auto v = pair[1].trimmed();
        bool ok = false;
        int index = v.toInt(&ok);
        s["columns"][pair[0].trimmed().toStdString()] = ok ? J(index) : J(v.toStdString());
    }
    int i = 0;
    for (auto name : {"expected_hz", "gyro_limit", "accel_limit"}) {
        auto t = fields[i++]->text().trimmed();
        if (t.isEmpty())
            continue;
        bool ok = false;
        double d = t.toDouble(&ok);
        if (!ok || d <= 0)
            throw std::invalid_argument("频率与量程需要正数");
        s[name] = d;
    }
    return J{{"channels", J::array({s})}};
}
} // namespace
Timeline::Timeline(QWidget *parent) : QDialog(parent) {
    setWindowTitle("惯性通道   /   时间质检");
    resize(1160, 710);
    auto layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    layout->setContentsMargins(16, 14, 16, 14);
    auto header = new QHBoxLayout;
    layout->addLayout(header);
    auto title = new QLabel("通道与时间质检");
    title->setObjectName("brand");
    header->addWidget(title);
    select = new QComboBox;
    select->setMinimumWidth(150);
    header->addWidget(select);
    header->addStretch();
    open = new QPushButton("打开 CSV / JSON…");
    jump = new QPushButton("下一处异常");
    jump->setObjectName("nextEvent");
    save = new QPushButton("导出诊断…");
    cancel = new QPushButton("取消");
    noise = new QPushButton("静止与噪声…");
    noise->setObjectName("imuNoise");
    noise->setEnabled(false);
    connect(noise, &QPushButton::clicked, this,
            [this] { ImuNoise(this, data, select->currentIndex()).exec(); });
    lag = new QPushButton("配对时差…");
    lag->setEnabled(false);
    connect(lag, &QPushButton::clicked, this, [this] { LagPlot(this, data, select->currentIndex()).exec(); });
    for (auto b : {open, jump, noise, lag, save, cancel})
        header->addWidget(b);
    jump->setEnabled(false);
    save->setEnabled(false);
    cancel->hide();
    summary = new QLabel("采样时刻保留整数纳秒，未提供量程时不推断饱和比例。");
    summary->setStyleSheet("background:#153440;color:#81dbd5;padding:10px");
    layout->addWidget(summary);
    auto chart = new RatePlot;
    plot = chart;
    plot->setMinimumHeight(160);
    layout->addWidget(plot, 2);
    alerts = new QLabel;
    alerts->setWordWrap(true);
    layout->addWidget(alerts);
    rows = new QTableView;
    rows->setObjectName("imuRows");
    rows->setSelectionBehavior(QAbstractItemView::SelectRows);
    rows->setSelectionMode(QAbstractItemView::SingleSelection);
    rows->verticalHeader()->hide();
    rows->verticalHeader()->setDefaultSectionSize(26);
    rows->setAlternatingRowColors(true);
    rows->setStyleSheet(
        "QTableView{gridline-color:#203548; selection-background-color:#225e60;selection-color:white}");
    layout->addWidget(rows, 4);
    chart->table = rows;
    status = new QLabel("角速度为 rad/s，加速度为 m/s²。配对角速度仅用于时差诊断。");
    layout->addWidget(status);
    for (auto w : {summary, alerts, status})
        w->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    connect(select, &QComboBox::currentIndexChanged, this, [this] { display(); });
    connect(open, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "打开输入", {}, "传感器数据 (*.csv *.txt *.json)");
        if (path.isEmpty())
            return;
        try {
            J spec = path.endsWith(".json", Qt::CaseInsensitive)
                         ? J::parse(bytes(fs::u8path(path.toStdString())))
                         : csvSpec(this, path);
            if (!spec.is_null())
                analyze(spec, QFileInfo(path).absolutePath());
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (job)
            job->cancel = true;
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新建诊断目录");
        if (!path.isEmpty())
            run({}, {}, path);
    });
    connect(jump, &QPushButton::clicked, this, [this] {
        auto &r = data->streams.at(select->currentIndex()).rows;
        int current = rows->currentIndex().row();
        for (int i = 1; i <= int(r.size()); ++i) {
            int k = (current + i) % int(r.size());
            if (r[k].flags) {
                rows->selectRow(k);
                rows->scrollTo(rows->model()->index(k, 0), QAbstractItemView::PositionAtCenter);
                break;
            }
        }
    });
}
Timeline::~Timeline() {
    if (job)
        job->cancel = true;
}
void Timeline::analyze(J config, QString base) {
    run(config, base, {});
}
void Timeline::run(J config, QString base, QString dest) {
    if (job)
        return;
    job = std::make_shared<Job>();
    open->setEnabled(false);
    save->setEnabled(false);
    cancel->show();
    status->setText(dest.isEmpty() ? "正在读取源文件并检查时间…" : "正在写入诊断目录…");
    auto watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, dest] {
        auto r = watcher->result();
        watcher->deleteLater();
        job.reset();
        open->setEnabled(true);
        cancel->hide();
        if (!r.error.isEmpty())
            status->setText(r.error);
        else if (!dest.isEmpty())
            status->setText("已写入 " + dest);
        else {
            QSignalBlocker guard(select);
            auto previous = rows->model();
            rows->setModel(nullptr);
            delete previous;
            data = r.channels;
            select->clear();
            for (auto &c : data->streams)
                select->addItem(QString::fromStdString(c.info.at("id").get<string>()));
            display();
        }
        save->setEnabled(bool(data));
    });
    watcher->setFuture(QtConcurrent::run([token = job, config, base, dest, snapshot = data] {
        try {
            if (dest.isEmpty())
                return Result{std::make_shared<Channels>(
                                  analyzeChannels(config, fs::u8path(base.toStdString()), *token)),
                              {}};
            saveChannels(*snapshot, fs::u8path(dest.toStdString()), *token);
            return Result{};
        } catch (const Cancelled &) {
            return Result{{}, "已取消"};
        } catch (const std::exception &e) {
            return Result{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void Timeline::display() {
    if (!data || select->currentIndex() < 0)
        return;
    auto &c = data->streams.at(select->currentIndex());
    lag->setEnabled(c.paired);
    noise->setEnabled(c.acceleration && !c.paired);
    auto &d = c.info;
    auto fmt = [&](string key, double scale = 1.) {
        auto &v = d.at(key);
        return v.is_null() ? QString("未知") : value(v.get<double>() * scale);
    };
    summary->setText(QString("%1 条    /    %2 段    /    有效 %3 s    /    %4 Hz        间隔中位 %5 ms    · "
                             "   P95 %6 ms    ·    最大 %7 ms")
                         .arg(fmt("samples"), fmt("segments"), fmt("valid_ns", 1e-9), fmt("rate_hz"),
                              fmt("median_ns", 1e-6), fmt("p95_ns", 1e-6), fmt("max_ns", 1e-6)));
    QStringList list;
    for (auto it = d.at("counts").begin(); it != d.at("counts").end(); ++it) {
        auto n = it.value().get<int>();
        if (!n)
            continue;
        const QStringList keys = {"duplicate", "out_of_order", "gap",        "stop",
                                  "restart",   "host_batch",   "saturation", "host_reverse"};
        int bit = keys.indexOf(QString::fromStdString(it.key()));
        if (bit >= 0)
            list << events(1u << bit) + " " + QString::number(n);
    }
    jump->setEnabled(!list.isEmpty());
    if (list.isEmpty())
        list << "未检出时间异常";
    list << "疑似丢样 " + fmt("estimated_missing") +
                (d["missing_fraction"].is_null() ? QString() : " / " + fmt("missing_fraction", 100) + "%") +
                "（按中位周期估算，停采除外）"
         << "饱和比例 " + (d["saturation_fraction"].is_null() ? QString("未知")
                                                              : fmt("saturation_fraction", 100) + "%");
    for (auto &o : data->report.at("overlap")) {
        if (o.at("a") != d.at("id") && o.at("b") != d.at("id"))
            continue;
        auto other = o.at(o.at("a") == d.at("id") ? "b" : "a").get<string>();
        list << "与 " + QString::fromStdString(other) + " 的共同有效时长 " +
                    (o.at("duration_ns").is_null() ? QString("未知，检查时钟或重启段")
                                                   : value(o.at("duration_ns").get<double>() * 1e-9) + " s");
    }
    alerts->setText(list.join("    /    "));
    auto old = rows->model();
    rows->setModel(new RowModel(c, rows));
    if (old)
        old->deleteLater();
    for (int i = 0; i < 17; ++i) {
        bool hide = (i >= 8 && i <= 10 && !c.acceleration) || (i >= 11 && i <= 13 && !c.paired) ||
                    (i >= 14 && !d.at("mapping").contains(i == 14   ? "temperature"
                                                          : i == 15 ? "status"
                                                                    : "host_ns"));
        rows->setColumnHidden(i, hide);
        rows->setColumnWidth(i, i == 2 || i == 16 ? 165 : i == 4 ? 100 : i < 2 ? 54 : 91);
    }
    auto chart = static_cast<RatePlot *>(plot);
    chart->chosen = 0;
    chart->assign(c);
    connect(rows->selectionModel(), &QItemSelectionModel::currentRowChanged, this,
            [chart](const QModelIndex &idx) {
                chart->chosen = idx.row();
                chart->update();
            });
    rows->selectRow(0);
    status->setText(QString("源时间 %1    ·    ω × %2 → rad/s    ·    %3    ·    %4")
                        .arg(QString::fromStdString(d.at("time_unit").get<string>()), fmt("gyro_scale"),
                             c.acceleration ? "a × " + fmt("accel_scale") + " → m/s²" : QString("缺加速度"),
                             c.paired         ? "配对表仅供时差诊断"
                             : c.acceleration ? "六轴输入，待检查静止与激励"
                                              : "不能求解六自由度"));
}
} // namespace studio
