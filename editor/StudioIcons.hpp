#pragma once

#include <QColor>
#include <QIcon>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPixmap>
#include <QPolygonF>
#include <cmath>

namespace rmj_ui {

enum class StudioIcon {
    Save,
    Import,
    Level,
    Play,
    Stop,
    Pause,
    Step,
    Undo,
    Redo,
    Content,
    Shaders,
    Tour,
    Select,
    Move,
    Rotate,
    Scale,
    WorldSpace,
    LocalSpace,
    Snap,
    Grid,
    Bounds,
    CamReset,
    Mesh3D,
    LightBulb,
    NpcPawn,
    Terrain,
    Folder,
    Search,
    Command
};

inline QIcon makeStudioIcon(StudioIcon kind, QColor color = QColor(224, 229, 238), int size = 16) {
    QPixmap pm(size, size);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing, true);

    const qreal s = (qreal)size;
    const qreal m = s * 0.14;
    const qreal cx = s * 0.5;
    const qreal cy = s * 0.5;
    QPen pen(color, std::max(1.25, s * 0.095), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);

    switch (kind) {
        case StudioIcon::Save: {
            QPainterPath box;
            box.moveTo(m, m);
            box.lineTo(s - m * 2.0, m);
            box.lineTo(s - m, m * 2.0);
            box.lineTo(s - m, s - m);
            box.lineTo(m, s - m);
            box.closeSubpath();
            p.drawPath(box);
            p.drawRect(QRectF(cx - s * 0.18, m, s * 0.36, s * 0.24));
            p.drawRect(QRectF(cx - s * 0.22, s * 0.56, s * 0.44, s * 0.28));
            break;
        }
        case StudioIcon::Import: {
            /* Tray bottom + crisp downward arrow into tray */
            p.drawLine(QPointF(cx, m), QPointF(cx, s * 0.64));
            p.drawLine(QPointF(cx - s * 0.20, s * 0.44), QPointF(cx, s * 0.66));
            p.drawLine(QPointF(cx + s * 0.20, s * 0.44), QPointF(cx, s * 0.66));
            QPainterPath tray;
            tray.moveTo(m, s * 0.62);
            tray.lineTo(m, s - m);
            tray.lineTo(s - m, s - m);
            tray.lineTo(s - m, s * 0.62);
            p.drawPath(tray);
            break;
        }
        case StudioIcon::Level: {
            const qreal g = s * 0.08;
            const qreal w = (s - 2.0 * m - g) * 0.5;
            p.drawRoundedRect(QRectF(m, m, w, w), 1.5, 1.5);
            p.drawRoundedRect(QRectF(m + w + g, m, w, w), 1.5, 1.5);
            p.drawRoundedRect(QRectF(m, m + w + g, w, w), 1.5, 1.5);
            p.drawRoundedRect(QRectF(m + w + g, m + w + g, w, w), 1.5, 1.5);
            break;
        }
        case StudioIcon::Play: {
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            QPolygonF tri;
            tri << QPointF(s * 0.28, s * 0.18) << QPointF(s * 0.80, cy) << QPointF(s * 0.28, s * 0.82);
            p.drawPolygon(tri);
            break;
        }
        case StudioIcon::Stop: {
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            p.drawRoundedRect(QRectF(s * 0.24, s * 0.24, s * 0.52, s * 0.52), 2.0, 2.0);
            break;
        }
        case StudioIcon::Pause: {
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            p.drawRoundedRect(QRectF(s * 0.26, s * 0.20, s * 0.18, s * 0.60), 1.5, 1.5);
            p.drawRoundedRect(QRectF(s * 0.56, s * 0.20, s * 0.18, s * 0.60), 1.5, 1.5);
            break;
        }
        case StudioIcon::Step: {
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            p.drawRoundedRect(QRectF(s * 0.20, s * 0.22, s * 0.13, s * 0.56), 1.2, 1.2);
            QPolygonF tri;
            tri << QPointF(s * 0.42, s * 0.22) << QPointF(s * 0.82, cy) << QPointF(s * 0.42, s * 0.78);
            p.drawPolygon(tri);
            break;
        }
        case StudioIcon::Undo: {
            QPainterPath arc;
            arc.moveTo(s * 0.24, s * 0.40);
            arc.cubicTo(s * 0.44, s * 0.20, s * 0.82, s * 0.28, s * 0.78, s * 0.62);
            arc.cubicTo(s * 0.75, s * 0.80, s * 0.46, s * 0.84, s * 0.30, s * 0.74);
            p.drawPath(arc);
            p.drawLine(QPointF(s * 0.22, s * 0.24), QPointF(s * 0.22, s * 0.44));
            p.drawLine(QPointF(s * 0.22, s * 0.44), QPointF(s * 0.42, s * 0.44));
            break;
        }
        case StudioIcon::Redo: {
            QPainterPath arc;
            arc.moveTo(s * 0.76, s * 0.40);
            arc.cubicTo(s * 0.56, s * 0.20, s * 0.18, s * 0.28, s * 0.22, s * 0.62);
            arc.cubicTo(s * 0.25, s * 0.80, s * 0.54, s * 0.84, s * 0.70, s * 0.74);
            p.drawPath(arc);
            p.drawLine(QPointF(s * 0.78, s * 0.24), QPointF(s * 0.78, s * 0.44));
            p.drawLine(QPointF(s * 0.78, s * 0.44), QPointF(s * 0.58, s * 0.44));
            break;
        }
        case StudioIcon::Content:
        case StudioIcon::Folder: {
            QPainterPath f;
            f.moveTo(m, s * 0.24);
            f.lineTo(s * 0.44, s * 0.24);
            f.lineTo(s * 0.54, s * 0.34);
            f.lineTo(s - m, s * 0.34);
            f.lineTo(s - m, s - m);
            f.lineTo(m, s - m);
            f.closeSubpath();
            p.drawPath(f);
            break;
        }
        case StudioIcon::Shaders: {
            QPolygonF d;
            d << QPointF(cx, m) << QPointF(s - m, cy) << QPointF(cx, s - m) << QPointF(m, cy);
            p.drawPolygon(d);
            p.drawLine(QPointF(cx, m), QPointF(cx, s - m));
            p.drawLine(QPointF(m, cy), QPointF(s - m, cy));
            break;
        }
        case StudioIcon::Tour: {
            p.drawEllipse(QRectF(m, m, s - 2 * m, s - 2 * m));
            QPainterPath qm;
            qm.moveTo(cx - s * 0.11, s * 0.38);
            qm.cubicTo(cx - s * 0.11, s * 0.25, cx + s * 0.12, s * 0.25, cx + s * 0.12, s * 0.39);
            qm.cubicTo(cx + s * 0.12, s * 0.49, cx, s * 0.50, cx, s * 0.59);
            p.drawPath(qm);
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            p.drawEllipse(QPointF(cx, s * 0.72), s * 0.06, s * 0.06);
            break;
        }
        case StudioIcon::Select: {
            QPolygonF cur;
            cur << QPointF(s * 0.26, s * 0.16)
                << QPointF(s * 0.26, s * 0.76)
                << QPointF(s * 0.44, s * 0.60)
                << QPointF(s * 0.58, s * 0.84)
                << QPointF(s * 0.68, s * 0.78)
                << QPointF(s * 0.54, s * 0.54)
                << QPointF(s * 0.76, s * 0.52);
            p.setBrush(color);
            p.drawPolygon(cur);
            break;
        }
        case StudioIcon::Move: {
            p.drawLine(QPointF(cx, m), QPointF(cx, s - m));
            p.drawLine(QPointF(m, cy), QPointF(s - m, cy));
            p.drawLine(QPointF(cx - s * 0.12, m + s * 0.12), QPointF(cx, m));
            p.drawLine(QPointF(cx + s * 0.12, m + s * 0.12), QPointF(cx, m));
            p.drawLine(QPointF(cx - s * 0.12, s - m - s * 0.12), QPointF(cx, s - m));
            p.drawLine(QPointF(cx + s * 0.12, s - m - s * 0.12), QPointF(cx, s - m));
            p.drawLine(QPointF(m + s * 0.12, cy - s * 0.12), QPointF(m, cy));
            p.drawLine(QPointF(m + s * 0.12, cy + s * 0.12), QPointF(m, cy));
            p.drawLine(QPointF(s - m - s * 0.12, cy - s * 0.12), QPointF(s - m, cy));
            p.drawLine(QPointF(s - m - s * 0.12, cy + s * 0.12), QPointF(s - m, cy));
            break;
        }
        case StudioIcon::Rotate: {
            p.drawArc(QRectF(m * 1.1, m * 1.1, s - 2.2 * m, s - 2.2 * m), 35 * 16, 290 * 16);
            p.drawLine(QPointF(s * 0.68, s * 0.18), QPointF(s * 0.80, s * 0.30));
            p.drawLine(QPointF(s * 0.80, s * 0.30), QPointF(s * 0.64, s * 0.34));
            break;
        }
        case StudioIcon::Scale: {
            p.drawRect(QRectF(m, s * 0.46, s * 0.40, s * 0.40));
            p.drawLine(QPointF(s * 0.48, s * 0.52), QPointF(s - m, m));
            p.drawLine(QPointF(s * 0.62, m), QPointF(s - m, m));
            p.drawLine(QPointF(s - m, m), QPointF(s - m, s * 0.38));
            break;
        }
        case StudioIcon::WorldSpace: {
            p.drawEllipse(QRectF(m, m, s - 2 * m, s - 2 * m));
            p.drawEllipse(QRectF(cx - s * 0.16, m, s * 0.32, s - 2 * m));
            p.drawLine(QPointF(m, cy), QPointF(s - m, cy));
            break;
        }
        case StudioIcon::LocalSpace:
        case StudioIcon::Mesh3D: {
            /* Isometric cube */
            QPointF top(cx, m);
            QPointF tl(m, s * 0.34);
            QPointF tr(s - m, s * 0.34);
            QPointF mid(cx, s * 0.52);
            QPointF bl(m, s * 0.72);
            QPointF br(s - m, s * 0.72);
            QPointF bot(cx, s - m);
            p.drawLine(top, tl); p.drawLine(top, tr);
            p.drawLine(tl, mid); p.drawLine(tr, mid);
            p.drawLine(tl, bl); p.drawLine(tr, br);
            p.drawLine(bl, bot); p.drawLine(br, bot);
            p.drawLine(mid, bot);
            break;
        }
        case StudioIcon::Snap: {
            QPainterPath u;
            u.moveTo(s * 0.28, m);
            u.lineTo(s * 0.28, s * 0.56);
            u.arcTo(QRectF(s * 0.28, s * 0.34, s * 0.44, s * 0.48), 180, 180);
            u.lineTo(s * 0.72, m);
            p.drawPath(u);
            p.drawLine(QPointF(s * 0.22, s * 0.28), QPointF(s * 0.34, s * 0.28));
            p.drawLine(QPointF(s * 0.66, s * 0.28), QPointF(s * 0.78, s * 0.28));
            break;
        }
        case StudioIcon::Grid: {
            const qreal a = s * 0.20, b = s * 0.50, c = s * 0.80;
            p.drawLine(QPointF(a, m), QPointF(a, s - m));
            p.drawLine(QPointF(b, m), QPointF(b, s - m));
            p.drawLine(QPointF(c, m), QPointF(c, s - m));
            p.drawLine(QPointF(m, a), QPointF(s - m, a));
            p.drawLine(QPointF(m, b), QPointF(s - m, b));
            p.drawLine(QPointF(m, c), QPointF(s - m, c));
            break;
        }
        case StudioIcon::Bounds: {
            const qreal l = s * 0.22;
            p.drawLine(QPointF(m, m), QPointF(m + l, m));
            p.drawLine(QPointF(m, m), QPointF(m, m + l));
            p.drawLine(QPointF(s - m, m), QPointF(s - m - l, m));
            p.drawLine(QPointF(s - m, m), QPointF(s - m, m + l));
            p.drawLine(QPointF(m, s - m), QPointF(m + l, s - m));
            p.drawLine(QPointF(m, s - m), QPointF(m, s - m - l));
            p.drawLine(QPointF(s - m, s - m), QPointF(s - m - l, s - m));
            p.drawLine(QPointF(s - m, s - m), QPointF(s - m, s - m - l));
            break;
        }
        case StudioIcon::CamReset: {
            p.drawArc(QRectF(m * 1.1, m * 1.1, s - 2.2 * m, s - 2.2 * m), 25 * 16, 285 * 16);
            p.drawLine(QPointF(s * 0.66, m), QPointF(s * 0.80, s * 0.26));
            p.drawLine(QPointF(s * 0.80, s * 0.26), QPointF(s * 0.62, s * 0.30));
            p.drawEllipse(QPointF(cx, cy), s * 0.14, s * 0.14);
            break;
        }
        case StudioIcon::LightBulb: {
            p.drawEllipse(QRectF(s * 0.26, m, s * 0.48, s * 0.48));
            p.drawLine(QPointF(s * 0.38, s * 0.72), QPointF(s * 0.62, s * 0.72));
            p.drawLine(QPointF(s * 0.41, s * 0.86), QPointF(s * 0.59, s * 0.86));
            break;
        }
        case StudioIcon::NpcPawn: {
            p.drawEllipse(QPointF(cx, s * 0.28), s * 0.16, s * 0.16);
            QPainterPath body;
            body.moveTo(s * 0.24, s - m);
            body.cubicTo(s * 0.24, s * 0.52, s * 0.76, s * 0.52, s * 0.76, s - m);
            body.closeSubpath();
            p.drawPath(body);
            break;
        }
        case StudioIcon::Terrain: {
            QPainterPath hill;
            hill.moveTo(m, s - m);
            hill.lineTo(s * 0.38, s * 0.32);
            hill.lineTo(s * 0.56, s * 0.58);
            hill.lineTo(s * 0.70, s * 0.40);
            hill.lineTo(s - m, s - m);
            hill.closeSubpath();
            p.drawPath(hill);
            break;
        }
        case StudioIcon::Search: {
            p.drawEllipse(QRectF(m, m, s * 0.52, s * 0.52));
            p.drawLine(QPointF(s * 0.58, s * 0.58), QPointF(s - m, s - m));
            break;
        }
        case StudioIcon::Command: {
            QPolygonF bolt;
            bolt << QPointF(s * 0.56, m)
                 << QPointF(s * 0.24, s * 0.54)
                 << QPointF(s * 0.50, s * 0.54)
                 << QPointF(s * 0.44, s - m)
                 << QPointF(s * 0.76, s * 0.46)
                 << QPointF(s * 0.50, s * 0.46);
            p.setBrush(color);
            p.drawPolygon(bolt);
            break;
        }
    }

    return QIcon(pm);
}

} // namespace rmj_ui
