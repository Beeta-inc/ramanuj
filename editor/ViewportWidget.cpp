#include "ViewportWidget.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QGuiApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QPlatformSurfaceEvent>
#include <QResizeEvent>
#include <QShowEvent>
#include <QStringList>
#include <QTimer>
#include <QVulkanInstance>
#include <QWheelEvent>
#include <QWindow>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#ifdef RMJ_EDITOR_HAS_VULKAN
#include <vulkan/vulkan.h>
extern "C" {
#include "ramanuj/core/log.h"
}

struct QtSurfaceAdapterCtx {
    QVulkanInstance* vkInst = nullptr;
    QWindow*         window = nullptr;
    std::vector<const char*> exts;
};

static const char* const* qt_get_inst_exts(void* ud, rmj_u32* out_count) {
    auto* c = static_cast<QtSurfaceAdapterCtx*>(ud);
    if (out_count) *out_count = c ? static_cast<rmj_u32>(c->exts.size()) : 0U;
    return (c && !c->exts.empty()) ? c->exts.data() : nullptr;
}

static rmj_result qt_create_surface(void* ud, void* /*raw_inst*/, rmj_u64* out_surf) {
    auto* c = static_cast<QtSurfaceAdapterCtx*>(ud);
    if (!c || !c->window || !out_surf) return RMJ_ERR_INVALID_ARG;
    VkSurfaceKHR s = QVulkanInstance::surfaceForWindow(c->window);
    if (s == VK_NULL_HANDLE) return RMJ_ERR_INTERNAL;
    *out_surf = static_cast<rmj_u64>(reinterpret_cast<uintptr_t>(s));
    return RMJ_OK;
}

static void qt_get_drawable_size(void* ud, rmj_u32* out_w, rmj_u32* out_h) {
    auto* c = static_cast<QtSurfaceAdapterCtx*>(ud);
    if (!c || !c->window) { if (out_w) *out_w = 0U; if (out_h) *out_h = 0U; return; }
    const qreal dpr = c->window->devicePixelRatio();
    if (out_w) *out_w = static_cast<rmj_u32>(std::max(0, static_cast<int>(std::lround(c->window->width() * dpr))));
    if (out_h) *out_h = static_cast<rmj_u32>(std::max(0, static_cast<int>(std::lround(c->window->height() * dpr))));
}

static bool qt_supports_present(void* ud, void* raw_pd, rmj_u32 qf) {
    auto* c = static_cast<QtSurfaceAdapterCtx*>(ud);
    if (!c || !c->vkInst || !c->window) return true;
    return c->vkInst->supportsPresent(static_cast<VkPhysicalDevice>(raw_pd), qf, c->window);
}

static bool loadSpvFile(const QString& path, QByteArray& out) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;
    out = f.readAll();
    return (!out.isEmpty() && (out.size() % 4) == 0);
}

static QString findShaderDir() {
    QStringList cands;
    const QByteArray env = qgetenv("RMJ_SHADER_DIR");
    if (!env.isEmpty()) cands << QString::fromUtf8(env);
    const QString exeDir = QCoreApplication::applicationDirPath();
    cands << QDir(exeDir).filePath("../share/ramanuj/shaders");
    cands << QDir(exeDir).filePath("shaders");
#ifdef RMJ_SHADER_SPV_DIR
    cands << QStringLiteral(RMJ_SHADER_SPV_DIR);
#endif
    for (const QString& d : cands) {
        if (QFile::exists(QDir(d).filePath("pbr.vert.spv")) &&
            QFile::exists(QDir(d).filePath("pbr.frag.spv")) &&
            QFile::exists(QDir(d).filePath("shadow.vert.spv"))) {
            return d;
        }
    }
    return QString();
}
#endif

ViewportWidget::ViewportWidget(rmj_editor* ed, QWidget* parent)
    : QWidget(parent), m_ed(ed) {
    setMinimumSize(480, 320);
    setAutoFillBackground(true);
    setMouseTracking(false);
}

ViewportWidget::~ViewportWidget() {
#ifdef RMJ_EDITOR_HAS_VULKAN
    shutdownVulkan();
#endif
}

void ViewportWidget::requestFrame() {
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (m_wantSwapchain && m_vkWindow && m_surfaceValid && m_vkWindow->isExposed()) {
        if (!m_presentQueued) {
            m_presentQueued = true;
            QTimer::singleShot(0, this, [this]() {
                m_presentQueued = false;
                if (!m_vkReady || !m_wantSwapchain || !m_surfaceValid ||
                    !m_vkWindow || !m_vkWindow->isExposed()) {
                    return;
                }
                rmj_u32 draws = 0U;
                const rmj_mat4 dummy = rmj_mat4_id();
                (void)renderWithVulkan(std::max(8, width()), std::max(8, height()), dummy, draws);
            });
        }
        return;
    }
#endif
    update();
}

void ViewportWidget::setSelectedEntity(rmj_entity_uuid uuid) {
    m_selected = uuid;
    requestFrame();
}

void ViewportWidget::setCameraOverride(bool active, rmj_vec3 pos, rmj_quat rot, float fovYRad) {
    m_camOverride = active;
    if (active) {
        m_overridePos = pos;
        m_overrideRot = rmj_quat_norm(rot);
        m_overrideFovY = RMJ_CLAMP(fovYRad, 0.087f, 2.6f);
    }
    requestFrame();
}

void ViewportWidget::refreshScene() {
    requestFrame();
}

void ViewportWidget::renderFrameNow() {
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (m_wantSwapchain && m_vkReady && m_surfaceValid && m_vkWindow && m_vkWindow->isExposed()) {
        rmj_u32 draws = 0U;
        const rmj_mat4 dummy = rmj_mat4_id();
        (void)renderWithVulkan(std::max(8, width()), std::max(8, height()), dummy, draws);
        return;
    }
#endif
    repaint();
}

void ViewportWidget::showEvent(QShowEvent* event) {
    QWidget::showEvent(event);
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (width() >= 8 && height() >= 8) {
        (void)ensureVulkan(width(), height());
    }
#endif
}

bool ViewportWidget::eventFilter(QObject* obj, QEvent* event) {
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (obj == m_vkWindow && event) {
        switch (event->type()) {
            case QEvent::PlatformSurface: {
                auto* pse = static_cast<QPlatformSurfaceEvent*>(event);
                if (pse->surfaceEventType() == QPlatformSurfaceEvent::SurfaceAboutToBeDestroyed) {
                    /* Strict Vulkan ordering: destroy VkSwapchainKHR BEFORE Qt calls vkDestroySurfaceKHR */
                    m_surfaceValid = false;
                    destroyNativeSwapchain();
                } else if (pse->surfaceEventType() == QPlatformSurfaceEvent::SurfaceCreated) {
                    m_surfaceValid = true;
                    requestFrame();
                }
                return false;
            }
            case QEvent::MouseButtonPress: {
                auto* me = static_cast<QMouseEvent*>(event);
                mousePressEvent(me);
                return false;
            }
            case QEvent::MouseMove: {
                auto* me = static_cast<QMouseEvent*>(event);
                mouseMoveEvent(me);
                return false;
            }
            case QEvent::Wheel: {
                auto* we = static_cast<QWheelEvent*>(event);
                wheelEvent(we);
                return false;
            }
            case QEvent::Resize:
                if (m_swapchain && m_surfaceValid && m_vkWindow->isExposed() &&
                    width() > 0 && height() > 0) {
                    const qreal dpr = m_vkWindow->devicePixelRatio();
                    (void)rmj_vk_swapchain_resize(
                        m_swapchain,
                        static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->width() * dpr)))),
                        static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->height() * dpr)))));
                }
                requestFrame();
                return false;
            case QEvent::Expose:
                if (m_vkWindow->isExposed()) {
                    m_surfaceValid = true;
                    requestFrame();
                }
                return false;
            default:
                break;
        }
    }
#else
    (void)obj;
    (void)event;
#endif
    return QWidget::eventFilter(obj, event);
}

void ViewportWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (m_vkContainer) {
        m_vkContainer->setGeometry(rect());
    }
    if (m_swapchain && m_surfaceValid && m_vkWindow && m_vkWindow->isExposed() &&
        width() > 0 && height() > 0) {
        const qreal dpr = m_vkWindow->devicePixelRatio();
        (void)rmj_vk_swapchain_resize(
            m_swapchain,
            static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->width() * dpr)))),
            static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->height() * dpr)))));
    }
#endif
}

#ifdef RMJ_EDITOR_HAS_VULKAN
bool ViewportWidget::ensureNativeWindow() {
    if (m_vkContainer) return true;
    if (!m_vk || !m_vkCaps.has_swapchain) return false;
    auto* rawInst = static_cast<VkInstance>(rmj_vk_get_instance_raw(m_vk));
    if (!rawInst) return false;

    m_vkInst = new QVulkanInstance();
    m_vkInst->setVkInstance(rawInst); /* Qt adopts without owning VkInstance */
    if (!m_vkInst->create()) {
        delete m_vkInst;
        m_vkInst = nullptr;
        return false;
    }

    /* Do NOT call m_vkWindow->create() or create VkSwapchainKHR before createWindowContainer():
     * reparenting on Wayland destroys the pre-reparent wl_surface / VkSurfaceKHR. */
    m_vkWindow = new QWindow();
    m_vkWindow->setSurfaceType(QSurface::VulkanSurface);
    m_vkWindow->setVulkanInstance(m_vkInst);
    m_vkWindow->installEventFilter(this);

    m_vkContainer = QWidget::createWindowContainer(m_vkWindow, this);
    m_vkContainer->setGeometry(rect());
    m_vkContainer->show();
    m_wantSwapchain = true;
    m_surfaceValid = m_vkWindow->isExposed();
    return true;
}

bool ViewportWidget::ensureSwapchainCreated() {
    if (m_swapchain) return true;
    if (!m_vk || !m_vkInst || !m_vkWindow || !m_surfaceValid || !m_vkWindow->isExposed()) {
        return false;
    }
    if (QVulkanInstance::surfaceForWindow(m_vkWindow) == VK_NULL_HANDLE) {
        return false;
    }
    const qreal dpr = m_vkWindow->devicePixelRatio();
    const rmj_u32 dw = static_cast<rmj_u32>(std::max(0, static_cast<int>(std::lround(m_vkWindow->width() * dpr))));
    const rmj_u32 dh = static_cast<rmj_u32>(std::max(0, static_cast<int>(std::lround(m_vkWindow->height() * dpr))));
    if (dw == 0U || dh == 0U) return false;

    delete m_surfCtx;
    m_surfCtx = new QtSurfaceAdapterCtx{};
    m_surfCtx->vkInst = m_vkInst;
    m_surfCtx->window = m_vkWindow;
    rmj_vk_surface_provider prov{};
    prov.create_surface = qt_create_surface;
    prov.destroy_surface = nullptr; /* Single-owner: QWindow destroys Qt-managed VkSurfaceKHR */
    prov.get_drawable_size = qt_get_drawable_size;
    prov.supports_present = qt_supports_present;
    prov.user_data = m_surfCtx;

    rmj_vk_swapchain_desc scd{};
    scd.struct_size = static_cast<rmj_u32>(sizeof(scd));
    scd.provider = &prov;
    scd.width = dw;
    scd.height = dh;
    scd.present_mode = RMJ_VK_PRESENT_MAILBOX;
    scd.srgb = false;
    if (!rmj_result_is_ok(rmj_vk_swapchain_create(m_vk, &scd, &m_swapchain))) {
        m_swapchain = nullptr;
        delete m_surfCtx;
        m_surfCtx = nullptr;
        return false;
    }
    return true;
}

void ViewportWidget::destroyNativeSwapchain() {
    if (m_vk) {
        (void)rmj_vk_wait_idle(m_vk);
    }
    if (m_swapchain) {
        rmj_vk_swapchain_destroy(m_swapchain);
        m_swapchain = nullptr;
    }
    delete m_surfCtx;
    m_surfCtx = nullptr;
    m_useSwapchain = false;
}

bool ViewportWidget::ensureVulkan(int w, int h) {
    if (m_vkReady) {
        if (!m_useSwapchain && w > 0 && h > 0) {
            (void)rmj_vk_pipeline_resize(m_vk, static_cast<rmj_u32>(w), static_cast<rmj_u32>(h));
        }
        return true;
    }
    if (m_vkTried) return false;
    m_vkTried = true;

    const QString shDir = findShaderDir();
    if (shDir.isEmpty()) {
        RMJ_LOGW("editor", "SPIR-V shader directory not found; using software wireframe fallback");
        return false;
    }
    QByteArray vSpv, fSpv, sSpv;
    if (!loadSpvFile(QDir(shDir).filePath("pbr.vert.spv"), vSpv) ||
        !loadSpvFile(QDir(shDir).filePath("pbr.frag.spv"), fSpv) ||
        !loadSpvFile(QDir(shDir).filePath("shadow.vert.spv"), sSpv)) {
        RMJ_LOGW("editor", "Failed to load SPIR-V shaders from %s", shDir.toUtf8().constData());
        return false;
    }

    const bool wantInteractive =
        (QGuiApplication::platformName() != QStringLiteral("offscreen")) &&
        (qgetenv("RMJ_FORCE_OFFSCREEN") != "1");

    QtSurfaceAdapterCtx extCtx{};
    rmj_vk_surface_provider extProv{};
    if (wantInteractive) {
        extCtx.exts.push_back(VK_KHR_SURFACE_EXTENSION_NAME);
        const QString plat = QGuiApplication::platformName();
        if (plat == QStringLiteral("wayland")) {
            extCtx.exts.push_back("VK_KHR_wayland_surface");
        } else {
            extCtx.exts.push_back("VK_KHR_xcb_surface");
        }
        extProv.get_instance_extensions = qt_get_inst_exts;
        extProv.user_data = &extCtx;
    }

    rmj_vk_desc vd{};
    vd.struct_size = static_cast<rmj_u32>(sizeof(vd));
    vd.app_name = "RamanujEditor";
    vd.enable_validation = true;
    vd.surface_provider = wantInteractive ? &extProv : nullptr;
    vd.enable_swapchain = wantInteractive;
    if (!rmj_result_is_ok(rmj_vk_create(&vd, &m_vk))) {
        m_vk = nullptr;
        RMJ_LOGW("editor", "No Vulkan GPU available; using software wireframe fallback");
        return false;
    }
    rmj_vk_get_caps(m_vk, &m_vkCaps);

    rmj_vk_pipeline_desc pd{};
    pd.struct_size = static_cast<rmj_u32>(sizeof(pd));
    pd.vert_spv = vSpv.constData();
    pd.vert_spv_size = static_cast<rmj_usize>(vSpv.size());
    pd.frag_spv = fSpv.constData();
    pd.frag_spv_size = static_cast<rmj_usize>(fSpv.size());
    pd.shadow_vert_spv = sSpv.constData();
    pd.shadow_vert_spv_size = static_cast<rmj_usize>(sSpv.size());
    pd.width = static_cast<rmj_u32>(std::max(64, w));
    pd.height = static_cast<rmj_u32>(std::max(64, h));
    pd.shadow_resolution = 1024U;
    if (!rmj_result_is_ok(rmj_vk_pipeline_init(m_vk, &pd))) {
        shutdownVulkan();
        return false;
    }

    if (!rmj_result_is_ok(rmj_render_snapshot_init(&m_snap, nullptr, 1024U, 64U))) {
        shutdownVulkan();
        return false;
    }
    m_snapReady = true;

    if (wantInteractive && !ensureNativeWindow()) {
        RMJ_LOGW("editor", "Native QWindow+QVulkanInstance unavailable; using offscreen RGBA8 readback");
    }

    /* Editor viewport reference floor mesh + subtle checker texture (never saved to scene) */
    rmj_vertex fv[4]{};
    const float S = 24.0f;
    const float Y = -0.002f;
    const float UV = 12.0f;
    fv[0].pos = rmj_v3(-S, Y,  S); fv[0].normal = rmj_v3(0, 1, 0); fv[0].tangent = rmj_v4(1, 0, 0, 1); fv[0].uv = rmj_v2(0,  0);  fv[0].color = rmj_v4(1, 1, 1, 1);
    fv[1].pos = rmj_v3( S, Y,  S); fv[1].normal = rmj_v3(0, 1, 0); fv[1].tangent = rmj_v4(1, 0, 0, 1); fv[1].uv = rmj_v2(UV, 0);  fv[1].color = rmj_v4(1, 1, 1, 1);
    fv[2].pos = rmj_v3( S, Y, -S); fv[2].normal = rmj_v3(0, 1, 0); fv[2].tangent = rmj_v4(1, 0, 0, 1); fv[2].uv = rmj_v2(UV, UV); fv[2].color = rmj_v4(1, 1, 1, 1);
    fv[3].pos = rmj_v3(-S, Y, -S); fv[3].normal = rmj_v3(0, 1, 0); fv[3].tangent = rmj_v4(1, 0, 0, 1); fv[3].uv = rmj_v2(0,  UV); fv[3].color = rmj_v4(1, 1, 1, 1);
    rmj_u32 fi[6] = { 0U, 1U, 2U, 0U, 2U, 3U };
    rmj_mesh_payload fp{};
    fp.vertices = fv;
    fp.vertex_count = 4U;
    fp.indices = fi;
    fp.index_count = 6U;
    fp.bounds = { rmj_v3(-S, Y, -S), rmj_v3(S, Y, S) };
    (void)rmj_vk_upload_mesh(m_vk, &fp, &m_floorMesh);

    const rmj_u32 T = 64U;
    std::vector<rmj_u8> fpx(static_cast<size_t>(T) * T * 4U);
    for (rmj_u32 y = 0U; y < T; ++y) {
        for (rmj_u32 x = 0U; x < T; ++x) {
            const bool border = (x == 0U || y == 0U || x == T - 1U || y == T - 1U);
            const bool alt = (((x / (T / 2U)) + (y / (T / 2U))) & 1U) != 0U;
            const rmj_u8 v = border ? 105U : (alt ? 66U : 56U);
            const size_t idx = (static_cast<size_t>(y) * T + x) * 4U;
            fpx[idx + 0U] = v;
            fpx[idx + 1U] = static_cast<rmj_u8>(v + 4U);
            fpx[idx + 2U] = static_cast<rmj_u8>(v + 12U);
            fpx[idx + 3U] = 255U;
        }
    }
    rmj_texture_payload tp{ fpx.data(), T, T, true };
    (void)rmj_vk_upload_texture(m_vk, &tp, &m_floorTex);

    m_vkReady = true;
    RMJ_LOGI("editor", "Vulkan viewport ready: %s (mode=%s, val=%d, timeline=%d)",
             m_vkCaps.device_name, m_wantSwapchain ? "QWindow+QVulkanInstance" : "offscreen",
             (int)m_vkCaps.validation_enabled, (int)m_vkCaps.has_timeline_semaphores);
    return true;
}

void ViewportWidget::shutdownVulkan() {
    if (m_vk) {
        /* Destroy swapchain BEFORE QWindow/VkSurfaceKHR, m_surfCtx, and VkInstance */
        destroyNativeSwapchain();
        m_wantSwapchain = false;
        m_surfaceValid = false;
        if (m_vkWindow) {
            m_vkWindow->removeEventFilter(this);
        }
        if (m_vkContainer) {
            delete m_vkContainer;
            m_vkContainer = nullptr;
            m_vkWindow = nullptr; /* owned by container once embedded */
        } else if (m_vkWindow) {
            delete m_vkWindow;
            m_vkWindow = nullptr;
        }
        if (m_vkInst) {
            delete m_vkInst;
            m_vkInst = nullptr;
        }

        const rmj_u64 valErrs = rmj_vk_validation_errors(m_vk);
        if (valErrs != 0ULL) {
            std::fprintf(stderr, "ERROR: Vulkan viewport recorded %llu validation errors\n",
                         static_cast<unsigned long long>(valErrs));
        }
        for (auto& kv : m_meshCache) {
            if (rmj_handle_is_valid(kv.second.handle.handle)) {
                (void)rmj_vk_destroy_mesh(m_vk, kv.second.handle);
            }
        }
        m_meshCache.clear();
        for (auto& kv : m_texCache) {
            if (rmj_handle_is_valid(kv.second.handle.handle)) {
                (void)rmj_vk_destroy_texture(m_vk, kv.second.handle);
            }
        }
        m_texCache.clear();
        if (rmj_handle_is_valid(m_floorMesh.handle)) {
            (void)rmj_vk_destroy_mesh(m_vk, m_floorMesh);
            m_floorMesh = RMJ_VK_MESH_H_INVALID;
        }
        if (rmj_handle_is_valid(m_floorTex.handle)) {
            (void)rmj_vk_destroy_texture(m_vk, m_floorTex);
            m_floorTex = RMJ_VK_TEX_H_INVALID;
        }
        rmj_vk_destroy(m_vk);
        m_vk = nullptr;
    }
    if (m_snapReady) {
        rmj_render_snapshot_destroy(&m_snap, nullptr);
        m_snapReady = false;
    }
    m_vkReady = false;
}

rmj_vk_mesh_h ViewportWidget::getOrUploadMesh(rmj_asset_id id, const rmj_mesh_payload* mp) {
    if (!m_vk || !mp || id.value == 0ULL) return RMJ_VK_MESH_H_INVALID;
    auto it = m_meshCache.find(id.value);
    if (it != m_meshCache.end()) {
        if (it->second.payloadPtr == mp && rmj_handle_is_valid(it->second.handle.handle)) {
            return it->second.handle;
        }
        if (rmj_handle_is_valid(it->second.handle.handle)) {
            (void)rmj_vk_destroy_mesh(m_vk, it->second.handle);
        }
        m_meshCache.erase(it);
    }
    rmj_vk_mesh_h h = RMJ_VK_MESH_H_INVALID;
    if (!rmj_result_is_ok(rmj_vk_upload_mesh(m_vk, mp, &h))) return RMJ_VK_MESH_H_INVALID;
    m_meshCache[id.value] = { h, mp };
    return h;
}

rmj_vk_tex_h ViewportWidget::getOrUploadTex(rmj_asset_id id, const rmj_asset_manager* amgr) {
    if (!m_vk || !amgr || id.value == 0ULL) return RMJ_VK_TEX_H_INVALID;
    const rmj_asset_h ah = rmj_asset_find_by_id(amgr, id);
    if (!rmj_handle_is_valid(ah.handle) ||
        rmj_asset_get_type(amgr, ah) != RMJ_ASSET_TEXTURE ||
        rmj_asset_get_state(amgr, ah) != RMJ_ASSET_STATE_READY) {
        return RMJ_VK_TEX_H_INVALID;
    }
    const auto* tp = static_cast<const rmj_texture_payload*>(rmj_asset_get_payload(amgr, ah));
    if (!tp || !tp->pixels) return RMJ_VK_TEX_H_INVALID;

    auto it = m_texCache.find(id.value);
    if (it != m_texCache.end()) {
        if (it->second.payloadPtr == tp && rmj_handle_is_valid(it->second.handle.handle)) {
            return it->second.handle;
        }
        if (rmj_handle_is_valid(it->second.handle.handle)) {
            (void)rmj_vk_destroy_texture(m_vk, it->second.handle);
        }
        m_texCache.erase(it);
    }
    rmj_vk_tex_h h = RMJ_VK_TEX_H_INVALID;
    if (!rmj_result_is_ok(rmj_vk_upload_texture(m_vk, tp, &h))) return RMJ_VK_TEX_H_INVALID;
    m_texCache[id.value] = { h, tp };
    return h;
}

bool ViewportWidget::renderWithVulkan(int w, int h, const rmj_mat4& /*viewProj*/, rmj_u32& outDraws) {
    outDraws = 0U;
    if (!m_ed || w < 8 || h < 8 || !ensureVulkan(w, h)) return false;

    const float cp = std::cos(m_pitch);
    const rmj_vec3 orbitPos = rmj_v3(
        m_targetX + m_distance * cp * std::sin(m_yaw),
        m_targetY + m_distance * std::sin(m_pitch),
        m_targetZ + m_distance * cp * std::cos(m_yaw)
    );
    const rmj_quat qYaw = rmj_quat_from_axis_angle(rmj_v3(0.0f, 1.0f, 0.0f), m_yaw);
    const rmj_quat qPitch = rmj_quat_from_axis_angle(rmj_v3(1.0f, 0.0f, 0.0f), -m_pitch);

    rmj_render_snapshot_reset(&m_snap);
    if (m_camOverride) {
        m_snap.camera.position = m_overridePos;
        m_snap.camera.rotation = m_overrideRot;
        m_snap.camera.fov_y_rad = m_overrideFovY;
    } else {
        m_snap.camera.position = orbitPos;
        m_snap.camera.rotation = rmj_quat_mul(qYaw, qPitch);
        m_snap.camera.fov_y_rad = 1.04719755f;
    }
    m_snap.camera.aspect = static_cast<float>(w) / static_cast<float>(h);
    m_snap.camera.near_z = 0.1f;
    m_snap.camera.far_z = 0.0f;
    m_snap.camera.reverse_z = true;
    rmj_render_camera_build(&m_snap.camera);

    const rmj_vec3 sunDir = rmj_v3_norm(rmj_v3(0.55f, -0.78f, -0.30f));
    rmj_render_compute_csm(&m_snap.camera, sunDir, 80.0f, 4U, 0.65f, m_snap.cascades);
    m_snap.cascade_count = 4U;

    std::vector<rmj_vk_mesh_h> meshes;
    std::vector<rmj_vk_material_ubo> mats;
    std::vector<rmj_vk_material_textures> texs;

    if (rmj_handle_is_valid(m_floorMesh.handle)) {
        rmj_render_draw_item& di = m_snap.draws[m_snap.draw_count++];
        di.world = rmj_mat4_id();
        di.normal_mat = rmj_mat4_id();
        di.casts_shadow = false;
        meshes.push_back(m_floorMesh);
        mats.push_back({ rmj_v4(1, 1, 1, 1), rmj_v4(0, 0, 0, 0), 0.0f, 0.9f, 1.0f, 0.0f });
        texs.push_back({ m_floorTex, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID });
    }

    const rmj_asset_manager* amgr = rmj_editor_assets(m_ed);
    const rmj_u32 ecount = rmj_editor_entity_count(m_ed);
    for (rmj_u32 i = 0U; i < ecount && m_snap.draw_count < m_snap.draw_cap; ++i) {
        const rmj_entity_uuid uuid = rmj_editor_entity_uuid_at(m_ed, i);
        if (!rmj_editor_entity_has_component(m_ed, uuid, RMJ_EDITOR_COMP_MESH) || !amgr) continue;
        rmj_variant vMesh{}, vMat{}, vVis{}, vShad{};
        const bool visOk = rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, uuid, RMJ_EDITOR_COMP_MESH, "visible", &vVis)) && vVis.type == RMJ_FIELD_BOOL;
        if (visOk && !vVis.val.b) continue;
        if (!rmj_result_is_ok(rmj_editor_entity_get_property(
                m_ed, uuid, RMJ_EDITOR_COMP_MESH, "mesh_id", &vMesh)) ||
            vMesh.type != RMJ_FIELD_ASSET_ID || vMesh.val.u64 == 0ULL) {
            continue;
        }
        const rmj_asset_id meshId{ vMesh.val.u64 };
        const rmj_asset_h ah = rmj_asset_find_by_id(amgr, meshId);
        if (!rmj_handle_is_valid(ah.handle) ||
            rmj_asset_get_type(amgr, ah) != RMJ_ASSET_MESH ||
            rmj_asset_get_state(amgr, ah) != RMJ_ASSET_STATE_READY) {
            continue;
        }
        const auto* mp = static_cast<const rmj_mesh_payload*>(rmj_asset_get_payload(amgr, ah));
        if (!mp) continue;
        const rmj_vk_mesh_h gm = getOrUploadMesh(meshId, mp);
        if (!rmj_handle_is_valid(gm.handle)) continue;

        rmj_mat4 world = rmj_mat4_id();
        if (!rmj_editor_entity_get_world_matrix(m_ed, uuid, &world)) continue;
        const bool shOk = rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, uuid, RMJ_EDITOR_COMP_MESH, "casts_shadow", &vShad)) && vShad.type == RMJ_FIELD_BOOL;

        rmj_asset_id matId = mp->material_id;
        if (rmj_result_is_ok(rmj_editor_entity_get_property(
                m_ed, uuid, RMJ_EDITOR_COMP_MESH, "material_id", &vMat)) &&
            vMat.type == RMJ_FIELD_ASSET_ID && vMat.val.u64 != 0ULL) {
            matId = rmj_asset_id{ vMat.val.u64 };
        }

        const bool isSel = (uuid == m_selected);
        rmj_vk_material_ubo mu{
            isSel ? rmj_v4(1.0f, 0.85f, 0.65f, 1.0f) : rmj_v4(0.85f, 0.88f, 0.92f, 1.0f),
            rmj_v4(0, 0, 0, 0),
            0.1f, 0.55f, 1.0f, 1.0f
        };
        rmj_vk_material_textures mt{
            RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID, RMJ_VK_TEX_H_INVALID
        };
        if (matId.value != 0ULL) {
            const rmj_asset_h mh = rmj_asset_find_by_id(amgr, matId);
            if (rmj_handle_is_valid(mh.handle) &&
                rmj_asset_get_type(amgr, mh) == RMJ_ASSET_MATERIAL &&
                rmj_asset_get_state(amgr, mh) == RMJ_ASSET_STATE_READY) {
                const auto* matp = static_cast<const rmj_material_payload*>(rmj_asset_get_payload(amgr, mh));
                if (matp) {
                    mu.base_color = isSel
                        ? rmj_v4(std::min(1.0f, matp->base_color.x * 1.15f),
                                 std::min(1.0f, matp->base_color.y * 1.02f),
                                 matp->base_color.z * 0.85f, matp->base_color.w)
                        : matp->base_color;
                    mu.emissive_pad = rmj_v4(matp->emissive.x, matp->emissive.y, matp->emissive.z, 0.0f);
                    mu.metallic = matp->metallic;
                    mu.roughness = matp->roughness;
                    mu.normal_scale = matp->normal_scale;
                    mt.albedo   = getOrUploadTex(matp->albedo_tex, amgr);
                    mt.normal   = getOrUploadTex(matp->normal_tex, amgr);
                    mt.mr       = getOrUploadTex(matp->mr_tex, amgr);
                    mt.emissive = getOrUploadTex(matp->emissive_tex, amgr);
                }
            }
        }

        rmj_render_draw_item& di = m_snap.draws[m_snap.draw_count++];
        di.world = world;
        di.normal_mat = rmj_mat4_normal_cofactor(world);
        di.casts_shadow = !shOk || vShad.val.b;
        meshes.push_back(gm);
        mats.push_back(mu);
        texs.push_back(mt);
        outDraws++;
    }

    if (m_wantSwapchain) {
        if (!m_swapchain) {
            (void)ensureSwapchainCreated();
        }
        if (m_swapchain && m_surfaceValid && m_vkWindow && m_vkWindow->isExposed()) {
            m_useSwapchain = true;
            bool needsRecreate = false;
            const rmj_result pr = rmj_vk_swapchain_render_and_present(
                m_swapchain, &m_snap, meshes.data(), mats.data(), texs.data(),
                static_cast<rmj_u32>(meshes.size()),
                sunDir, 3.8f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f, &needsRecreate);
            if (needsRecreate && m_surfaceValid && m_vkWindow->isExposed() &&
                m_vkWindow->width() > 0 && m_vkWindow->height() > 0) {
                const qreal dpr = m_vkWindow->devicePixelRatio();
                (void)rmj_vk_swapchain_resize(
                    m_swapchain,
                    static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->width() * dpr)))),
                    static_cast<rmj_u32>(std::max(1, static_cast<int>(std::lround(m_vkWindow->height() * dpr)))));
            }
            return rmj_result_is_ok(pr);
        }
        m_useSwapchain = false;
    }

    if (m_frameImg.width() != w || m_frameImg.height() != h || m_frameImg.format() != QImage::Format_RGBA8888) {
        m_frameImg = QImage(w, h, QImage::Format_RGBA8888);
    }
    const rmj_usize bytes = static_cast<rmj_usize>(w) * static_cast<rmj_usize>(h) * 4U;
    return rmj_result_is_ok(rmj_vk_render_offscreen_textured(
        m_vk, &m_snap, meshes.data(), mats.data(), texs.data(),
        static_cast<rmj_u32>(meshes.size()),
        sunDir, 3.8f, rmj_v3(1.0f, 0.96f, 0.90f), 1.0f,
        m_frameImg.bits(), bytes));
}
#endif

void ViewportWidget::paintEvent(QPaintEvent* /*event*/) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const int iw = width();
    const int ih = height();
    const float w = static_cast<float>(iw);
    const float h = static_cast<float>(ih);
    if (w < 8.0f || h < 8.0f) return;

    rmj_mat4 view = rmj_mat4_id();
    rmj_mat4 proj = rmj_mat4_id();
    if (m_camOverride) {
        const rmj_vec3 fwd = rmj_quat_rotate_v3(m_overrideRot, rmj_v3(0.0f, 0.0f, -1.0f));
        const rmj_vec3 up = rmj_quat_rotate_v3(m_overrideRot, rmj_v3(0.0f, 1.0f, 0.0f));
        view = rmj_mat4_look_at_rh(m_overridePos, rmj_v3_add(m_overridePos, fwd), up);
        proj = rmj_mat4_perspective_vk(m_overrideFovY, w / h, 0.1f, 500.0f);
    } else {
        const float cp = std::cos(m_pitch);
        const rmj_vec3 camPos = rmj_v3(
            m_targetX + m_distance * cp * std::sin(m_yaw),
            m_targetY + m_distance * std::sin(m_pitch),
            m_targetZ + m_distance * cp * std::cos(m_yaw)
        );
        const rmj_vec3 target = rmj_v3(m_targetX, m_targetY, m_targetZ);
        view = rmj_mat4_look_at_rh(camPos, target, rmj_v3(0.0f, 1.0f, 0.0f));
        proj = rmj_mat4_perspective_vk(1.04719755f, w / h, 0.1f, 500.0f);
    }
    const rmj_mat4 vp = rmj_mat4_mul(proj, view);

    auto project = [&](rmj_vec3 world, QPointF& outPt, float& outZ) -> bool {
        const rmj_vec4 clip = rmj_mat4_mul_v4(vp, rmj_v4(world.x, world.y, world.z, 1.0f));
        if (clip.w <= 0.05f) return false;
        const float nx = clip.x / clip.w;
        const float ny = clip.y / clip.w;
        outZ = clip.z / clip.w;
        outPt = QPointF((nx * 0.5f + 0.5f) * w, (0.5f - ny * 0.5f) * h);
        return true;
    };

    bool usedGpu = false;
    rmj_u32 gpuDraws = 0U;
#ifdef RMJ_EDITOR_HAS_VULKAN
    usedGpu = renderWithVulkan(iw, ih, vp, gpuDraws);
    if (usedGpu) {
        if (m_useSwapchain) {
            return;
        }
        p.drawImage(0, 0, m_frameImg);
    }
#endif

    if (!usedGpu) {
        p.fillRect(rect(), QColor(24, 27, 34));
        p.setPen(QPen(QColor(48, 53, 64), 1.0));
        for (int i = -10; i <= 10; ++i) {
            QPointF a, b;
            float za = 0.0f, zb = 0.0f;
            const float fi = static_cast<float>(i);
            if (project(rmj_v3(fi, 0.0f, -10.0f), a, za) && project(rmj_v3(fi, 0.0f, 10.0f), b, zb)) {
                p.drawLine(a, b);
            }
            if (project(rmj_v3(-10.0f, 0.0f, fi), a, za) && project(rmj_v3(10.0f, 0.0f, fi), b, zb)) {
                p.drawLine(a, b);
            }
        }
    }

    /* World origin axes overlay */
    QPointF o, ax, ay, az;
    float zo = 0.0f, zx = 0.0f, zy = 0.0f, zz = 0.0f;
    if (project(rmj_v3(0, 0, 0), o, zo)) {
        if (project(rmj_v3(2, 0, 0), ax, zx)) { p.setPen(QPen(QColor(235, 87, 87), 2.0)); p.drawLine(o, ax); }
        if (project(rmj_v3(0, 2, 0), ay, zy)) { p.setPen(QPen(QColor(111, 207, 151), 2.0)); p.drawLine(o, ay); }
        if (project(rmj_v3(0, 0, -2), az, zz)) { p.setPen(QPen(QColor(86, 156, 214), 2.0)); p.drawLine(o, az); }
    }

    if (!m_ed) return;
    const rmj_u32 ecount = rmj_editor_entity_count(m_ed);

    /* Software triangle fallback only when Vulkan is unavailable */
    if (!usedGpu) {
        const rmj_asset_manager* amgr = rmj_editor_assets(m_ed);
        struct Tri2D { QPointF p0, p1, p2; float depth; bool selected; float shade; };
        std::vector<Tri2D> tris;
        const rmj_vec3 sun = rmj_v3_norm_fallback(rmj_v3(0.45f, 0.8f, 0.35f), rmj_v3(0, 1, 0));
        for (rmj_u32 i = 0U; i < ecount; ++i) {
            const rmj_entity_uuid uuid = rmj_editor_entity_uuid_at(m_ed, i);
            rmj_mat4 world = rmj_mat4_id();
            if (!rmj_editor_entity_get_world_matrix(m_ed, uuid, &world)) continue;
            const bool isSel = (uuid == m_selected);
            if (!rmj_editor_entity_has_component(m_ed, uuid, RMJ_EDITOR_COMP_MESH) || !amgr) continue;
            rmj_variant vMesh{}, vVis{};
            const bool visOk = rmj_result_is_ok(rmj_editor_entity_get_property(
                m_ed, uuid, RMJ_EDITOR_COMP_MESH, "visible", &vVis)) && vVis.type == RMJ_FIELD_BOOL;
            if (visOk && !vVis.val.b) continue;
            if (!rmj_result_is_ok(rmj_editor_entity_get_property(
                    m_ed, uuid, RMJ_EDITOR_COMP_MESH, "mesh_id", &vMesh)) ||
                vMesh.type != RMJ_FIELD_ASSET_ID || vMesh.val.u64 == 0ULL) {
                continue;
            }
            const rmj_asset_h ah = rmj_asset_find_by_id(amgr, rmj_asset_id{ vMesh.val.u64 });
            if (!rmj_handle_is_valid(ah.handle) ||
                rmj_asset_get_type(amgr, ah) != RMJ_ASSET_MESH ||
                rmj_asset_get_state(amgr, ah) != RMJ_ASSET_STATE_READY) {
                continue;
            }
            const auto* mp = static_cast<const rmj_mesh_payload*>(rmj_asset_get_payload(amgr, ah));
            if (!mp || !mp->vertices || !mp->indices) continue;
            for (rmj_u32 t = 0U; t + 2U < mp->index_count; t += 3U) {
                const rmj_u32 i0 = mp->indices[t], i1 = mp->indices[t + 1U], i2 = mp->indices[t + 2U];
                if (i0 >= mp->vertex_count || i1 >= mp->vertex_count || i2 >= mp->vertex_count) continue;
                const rmj_vec3 w0 = rmj_mat4_transform_point(world, mp->vertices[i0].pos);
                const rmj_vec3 w1 = rmj_mat4_transform_point(world, mp->vertices[i1].pos);
                const rmj_vec3 w2 = rmj_mat4_transform_point(world, mp->vertices[i2].pos);
                QPointF s0, s1, s2;
                float z0 = 0, z1 = 0, z2 = 0;
                if (project(w0, s0, z0) && project(w1, s1, z1) && project(w2, s2, z2)) {
                    const rmj_vec3 fn = rmj_v3_norm_fallback(
                        rmj_v3_cross(rmj_v3_sub(w1, w0), rmj_v3_sub(w2, w0)), rmj_v3(0, 1, 0));
                    const float ndl = RMJ_CLAMP(std::fabs(rmj_v3_dot(fn, sun)), 0.2f, 1.0f);
                    tris.push_back({ s0, s1, s2, (z0 + z1 + z2) / 3.0f, isSel, ndl });
                }
            }
        }
        std::sort(tris.begin(), tris.end(), [](const Tri2D& a, const Tri2D& b) { return a.depth > b.depth; });
        for (const auto& t : tris) {
            const QColor fill = t.selected
                ? QColor(static_cast<int>(240 * t.shade), static_cast<int>(160 * t.shade), static_cast<int>(70 * t.shade))
                : QColor(static_cast<int>(130 * t.shade), static_cast<int>(165 * t.shade), static_cast<int>(215 * t.shade));
            p.setBrush(fill);
            p.setPen(QPen(t.selected ? QColor(255, 210, 110) : QColor(45, 58, 78), 1.0));
            QPolygonF poly;
            poly << t.p0 << t.p1 << t.p2;
            p.drawPolygon(poly);
        }
    }

    /* Entity pivot markers & labels */
    for (rmj_u32 i = 0U; i < ecount; ++i) {
        const rmj_entity_uuid uuid = rmj_editor_entity_uuid_at(m_ed, i);
        rmj_mat4 world = rmj_mat4_id();
        if (!rmj_editor_entity_get_world_matrix(m_ed, uuid, &world)) continue;
        const bool isSel = (uuid == m_selected);
        const rmj_vec3 center = rmj_v3(world.m[12], world.m[13], world.m[14]);
        QPointF sc;
        float zc = 0.0f;
        if (project(center, sc, zc)) {
            p.setBrush(isSel ? QColor(242, 153, 74) : QColor(180, 190, 210));
            p.setPen(QPen(Qt::black, 1.0));
            p.drawEllipse(sc, isSel ? 5.5 : 3.5, isSel ? 5.5 : 3.5);
            const char* nm = rmj_editor_entity_name(m_ed, uuid);
            if (nm) {
                p.setPen(isSel ? QColor(255, 200, 120) : QColor(215, 222, 234));
                p.drawText(sc + QPointF(8.0, -6.0), QString::fromUtf8(nm));
            }
        }
    }

    /* HUD overlay */
    const QString mode = rmj_editor_is_pie_active(m_ed)
        ? (m_camOverride ? QStringLiteral("PIE + SEQ CAM") : QStringLiteral("PIE RUNNING"))
        : (m_camOverride ? QStringLiteral("EDIT + SEQ CAM") : QStringLiteral("EDIT"));
    p.setPen(QColor(215, 222, 234));
#ifdef RMJ_EDITOR_HAS_VULKAN
    if (usedGpu) {
        p.drawText(12, 20, QString("Vulkan PBR+CSM [%1] | %2 | Entities: %3 | Draws: %4 | LMB Orbit, RMB Pan, Wheel Zoom")
                   .arg(mode, QString::fromUtf8(m_vkCaps.device_name)).arg(ecount).arg(gpuDraws));
    } else
#endif
    {
        (void)gpuDraws;
        p.drawText(12, 20, QString("SW Fallback [%1] | Entities: %2 | LMB Orbit, RMB Pan, Wheel Zoom")
                   .arg(mode).arg(ecount));
    }
}

void ViewportWidget::mousePressEvent(QMouseEvent* event) {
    m_lastMouse = event->pos();
}

void ViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    const QPoint d = event->pos() - m_lastMouse;
    m_lastMouse = event->pos();
    if (d.manhattanLength() > 200) return;
    if (event->buttons() & Qt::LeftButton) {
        m_yaw -= static_cast<float>(d.x()) * 0.008f;
        m_pitch = RMJ_CLAMP(m_pitch + static_cast<float>(d.y()) * 0.008f, -1.45f, 1.45f);
        requestFrame();
    } else if (event->buttons() & Qt::RightButton) {
        const float cp = std::cos(m_pitch);
        const rmj_vec3 fwd = rmj_v3_norm_fallback(
            rmj_v3(-cp * std::sin(m_yaw), -std::sin(m_pitch), -cp * std::cos(m_yaw)),
            rmj_v3(0.0f, 0.0f, -1.0f));
        const rmj_vec3 right = rmj_v3_norm_fallback(rmj_v3_cross(fwd, rmj_v3(0.0f, 1.0f, 0.0f)), rmj_v3(1.0f, 0.0f, 0.0f));
        const rmj_vec3 up = rmj_v3_cross(right, fwd);
        const float panScale = m_distance * 0.0015f;
        m_targetX += (-right.x * static_cast<float>(d.x()) + up.x * static_cast<float>(d.y())) * panScale;
        m_targetY += (-right.y * static_cast<float>(d.x()) + up.y * static_cast<float>(d.y())) * panScale;
        m_targetZ += (-right.z * static_cast<float>(d.x()) + up.z * static_cast<float>(d.y())) * panScale;
        requestFrame();
    }
}

void ViewportWidget::wheelEvent(QWheelEvent* event) {
    const float delta = static_cast<float>(event->angleDelta().y()) / 120.0f;
    m_distance = RMJ_CLAMP(m_distance - delta * 1.2f, 1.5f, 150.0f);
    requestFrame();
}
