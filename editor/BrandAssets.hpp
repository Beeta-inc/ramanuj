#pragma once

#include <QColor>
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QIcon>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QStringList>
#include <algorithm>

namespace rmj_ui {

/** Resolve editor/assets/ramanujlogo.png regardless of working directory or build/ subdir. */
inline QString resolveLogoPath() {
    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QStringLiteral("editor/assets/ramanujlogo.png"),
        QStringLiteral("assets/ramanujlogo.png"),
        QDir(appDir).filePath(QStringLiteral("editor/assets/ramanujlogo.png")),
        QDir(appDir).filePath(QStringLiteral("assets/ramanujlogo.png")),
        QDir(appDir).filePath(QStringLiteral("../editor/assets/ramanujlogo.png")),
        QDir(appDir).filePath(QStringLiteral("../../editor/assets/ramanujlogo.png")),
    };
    for (const QString& p : candidates) {
        if (QFileInfo::exists(p)) {
            return QFileInfo(p).absoluteFilePath();
        }
    }
    return QString();
}

/** Load the full widescreen engine logo banner from editor/assets/ramanujlogo.png. */
inline QPixmap loadFullLogoPixmap() {
    const QString path = resolveLogoPath();
    if (path.isEmpty()) return QPixmap();
    return QPixmap(path);
}

/** Build a sharp square QIcon cropped around the geometric "R" monogram in the top glyph region. */
inline QIcon buildMonogramIcon() {
    QPixmap full = loadFullLogoPixmap();
    if (full.isNull()) return QIcon();

    QImage img = full.toImage().convertToFormat(QImage::Format_RGBA8888);
    const int w = img.width();
    const int h = img.height();
    if (w <= 0 || h <= 0) return QIcon();

    /* Sample top-left corner background luminance and locate the "R" glyph above wordmark (~top 68%). */
    const QColor bg = img.pixelColor(0, 0);
    const int yLimit = (int)(h * 0.68);
    int minX = w, minY = yLimit, maxX = -1, maxY = -1;
    for (int y = 0; y < yLimit; ++y) {
        for (int x = 0; x < w; ++x) {
            QColor c = img.pixelColor(x, y);
            int diff = std::abs(c.red() - bg.red())
                     + std::abs(c.green() - bg.green())
                     + std::abs(c.blue() - bg.blue());
            if (diff > 36) {
                minX = std::min(minX, x);
                minY = std::min(minY, y);
                maxX = std::max(maxX, x);
                maxY = std::max(maxY, y);
            }
        }
    }

    QImage glyph;
    if (maxX > minX && maxY > minY) {
        int gw = maxX - minX + 1;
        int gh = maxY - minY + 1;
        int side = (int)(std::max(gw, gh) * 1.32);

        glyph = QImage(side, side, QImage::Format_RGBA8888);
        glyph.fill(bg);
        int dstX = (side - gw) / 2;
        int dstY = (side - gh) / 2;
        QPainter p(&glyph);
        p.drawImage(dstX, dstY, img, minX, minY, gw, gh);
        p.end();
    } else {
        int side = std::min(w, yLimit);
        glyph = img.copy((w - side) / 2, 0, side, side);
    }

    QIcon icon;
    for (int sz : {24, 32, 48, 64, 128}) {
        QPixmap canvas(sz, sz);
        canvas.fill(Qt::transparent);
        QPainter p(&canvas);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        QPainterPath clip;
        clip.addRoundedRect(QRectF(0.5, 0.5, sz - 1.0, sz - 1.0), sz * 0.18, sz * 0.18);
        p.setClipPath(clip);
        p.drawImage(QRect(0, 0, sz, sz), glyph);
        p.setClipping(false);
        p.setPen(QPen(QColor(58, 72, 94), 1.0));
        p.drawRoundedRect(QRectF(0.5, 0.5, sz - 1.0, sz - 1.0), sz * 0.18, sz * 0.18);
        p.end();
        icon.addPixmap(canvas);
    }
    return icon;
}

/** Build a polished studio splash pixmap framed from editor/assets/ramanujlogo.png. */
inline QPixmap buildBrandedSplashPixmap(int width = 620, int height = 352) {
    QPixmap logo = loadFullLogoPixmap();
    QPixmap splash(width, height);
    splash.fill(QColor(17, 20, 26));
    QPainter p(&splash);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);

    if (!logo.isNull()) {
        QPixmap scaled = logo.scaled(width, height - 4, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        p.drawPixmap((width - scaled.width()) / 2, (height - 4 - scaled.height()) / 2, scaled);
    }
    /* Subtle cobalt accent bar at bottom edge + inner border */
    p.fillRect(0, height - 3, width, 3, QColor(46, 139, 255));
    p.setPen(QColor(45, 53, 68));
    p.drawRect(0, 0, width - 1, height - 1);
    p.end();
    return splash;
}

} // namespace rmj_ui
