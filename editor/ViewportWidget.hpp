#pragma once

#include <QImage>
#include <QPoint>
#include <QWidget>

#include <unordered_map>

extern "C" {
#include "ramanuj/editor/editor.h"
#ifdef RMJ_EDITOR_HAS_VULKAN
#  include "ramanuj/render/snapshot.h"
#  include "ramanuj/render/vulkan_backend.h"
#endif
}

class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    explicit ViewportWidget(rmj_editor* ed, QWidget* parent = nullptr);
    ~ViewportWidget() override;

    void setSelectedEntity(rmj_entity_uuid uuid);
    void refreshScene();
    void renderFrameNow();

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
#ifdef RMJ_EDITOR_HAS_VULKAN
    struct CachedMesh {
        rmj_vk_mesh_h handle = RMJ_VK_MESH_H_INVALID;
        const void*   payloadPtr = nullptr;
    };
    struct CachedTex {
        rmj_vk_tex_h handle = RMJ_VK_TEX_H_INVALID;
        const void*  payloadPtr = nullptr;
    };

    bool ensureVulkan(int w, int h);
    void shutdownVulkan();
    rmj_vk_mesh_h getOrUploadMesh(rmj_asset_id id, const rmj_mesh_payload* mp);
    rmj_vk_tex_h  getOrUploadTex(rmj_asset_id id, const rmj_asset_manager* amgr);
    bool renderWithVulkan(int w, int h, const rmj_mat4& viewProj, rmj_u32& outDraws);

    rmj_vk_backend* m_vk = nullptr;
    bool            m_vkTried = false;
    bool            m_vkReady = false;
    rmj_vk_caps     m_vkCaps{};
    rmj_vk_mesh_h   m_floorMesh = RMJ_VK_MESH_H_INVALID;
    rmj_vk_tex_h    m_floorTex = RMJ_VK_TEX_H_INVALID;
    rmj_render_snapshot m_snap{};
    bool            m_snapReady = false;
    std::unordered_map<uint64_t, CachedMesh> m_meshCache;
    std::unordered_map<uint64_t, CachedTex>  m_texCache;
    QImage          m_frameImg;
#endif

    rmj_editor*     m_ed = nullptr;
    rmj_entity_uuid m_selected = RMJ_ENTITY_UUID_INVALID;

    float m_yaw = 0.6f;
    float m_pitch = 0.42f;
    float m_distance = 12.0f;
    float m_targetX = 0.0f;
    float m_targetY = 1.0f;
    float m_targetZ = 0.0f;
    QPoint m_lastMouse;
};
