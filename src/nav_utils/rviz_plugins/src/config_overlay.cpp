// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "rviz_plugins/config_overlay.hpp"

#include <QFont>
#include <QFontMetrics>
#include <QImage>
#include <QPainter>
#include <QStringList>
#include <OgreHardwarePixelBuffer.h>
#include <OgreMaterialManager.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <Overlay/OgreOverlay.h>
#include <Overlay/OgreOverlayContainer.h>
#include <Overlay/OgreOverlayManager.h>

ConfigOverlay::ConfigOverlay(const rclcpp::Node::SharedPtr &node) {
  static unsigned sequence = 0;
  name_ = "NavConfiguration/" + std::to_string(sequence++);
  const auto configured = [&node](const std::string &key) {
    const auto parameter = "configuration." + key;
    if (!node->has_parameter(parameter))
      node->declare_parameter<std::string>(parameter, "未提供");
    return QString::fromStdString(node->get_parameter(parameter).as_string());
  };
  const QStringList lines{QStringLiteral("全局规划器：") + configured("global_planner"),
                          QStringLiteral("局部规划器：") + configured("local_planner"),
                          QStringLiteral("优化器：") + configured("plan_optimizer"),
                          QStringLiteral("控制器：") + configured("controller")};
  QFont font("Noto Sans CJK SC");
  font.setPixelSize(15);
  const QFontMetrics metrics(font);
  int width = 0;
  for (const auto &line : lines)
    width = std::max(width, metrics.horizontalAdvance(line));
  const int height = metrics.lineSpacing() * lines.size() + 20;
  width += 24;
  QImage image(width, height, QImage::Format_RGBA8888);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QColor(100, 116, 132));
    painter.setBrush(QColor(28, 39, 50, 220));
    painter.drawRoundedRect(QRectF(.5, .5, width - 1., height - 1.), 5, 5);
    painter.setFont(font);
    painter.setPen(QColor(237, 242, 247));
    for (int i = 0; i < lines.size(); ++i)
      painter.drawText(12, 10 + metrics.ascent() + i * metrics.lineSpacing(), lines[i]);
  }
  auto texture = Ogre::TextureManager::getSingleton().createManual(
      name_ + "/texture", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME,
      Ogre::TEX_TYPE_2D, width, height, 0, Ogre::PF_BYTE_RGBA, Ogre::TU_STATIC_WRITE_ONLY);
  texture->getBuffer()->blitFromMemory(
      Ogre::PixelBox(width, height, 1, Ogre::PF_BYTE_RGBA, image.bits()));
  auto material = Ogre::MaterialManager::getSingleton().create(
      name_ + "/material", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
  auto *pass = material->getTechnique(0)->getPass(0);
  pass->setLightingEnabled(false);
  pass->setDepthCheckEnabled(false);
  pass->setDepthWriteEnabled(false);
  pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
  pass->createTextureUnitState(texture->getName())->setTextureFiltering(Ogre::TFO_NONE);
  auto &manager = Ogre::OverlayManager::getSingleton();
  auto *panel = static_cast<Ogre::OverlayContainer *>(
      manager.createOverlayElement("Panel", name_ + "/panel"));
  panel->setMetricsMode(Ogre::GMM_PIXELS);
  panel->setPosition(12, 12);
  panel->setDimensions(width, height);
  panel->setMaterialName(material->getName());
  auto *overlay = manager.create(name_);
  overlay->setZOrder(500);
  overlay->add2D(panel);
  overlay->show();
}

ConfigOverlay::~ConfigOverlay() {
  auto &manager = Ogre::OverlayManager::getSingleton();
  manager.destroy(name_);
  manager.destroyOverlayElement(name_ + "/panel");
  Ogre::MaterialManager::getSingleton().remove(name_ + "/material");
  Ogre::TextureManager::getSingleton().remove(name_ + "/texture");
}

void ConfigOverlay::setVisible(bool visible) {
  auto *overlay = Ogre::OverlayManager::getSingleton().getByName(name_);
  if (visible)
    overlay->show();
  else
    overlay->hide();
}
