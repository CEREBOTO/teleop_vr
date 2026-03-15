#!/bin/bash
set -e

echo "======================================"
echo " NVIDIA 挂起/恢复黑屏修复脚本"
echo " 联想 Legion / Ubuntu 22.04 / RTX 4050"
echo "======================================"
echo ""

# 1. 启用 NVIDIA 显存保留
echo "[1/4] 创建 /etc/modprobe.d/nvidia-power-management.conf ..."
sudo tee /etc/modprobe.d/nvidia-power-management.conf > /dev/null <<'EOF'
# Fix: 挂起时保存全部显存内容，恢复时还原
options nvidia NVreg_PreserveVideoMemoryAllocations=1
options nvidia NVreg_TemporaryFilePath=/var/tmp
EOF
echo "      -> 已启用 PreserveVideoMemoryAllocations=1"
echo "      -> 已设置 TemporaryFilePath=/var/tmp"
echo ""

# 2. 确保 NVIDIA 电源管理 systemd 服务已启用
echo "[2/4] 启用 NVIDIA 电源管理 systemd 服务 ..."
sudo systemctl enable nvidia-suspend.service
sudo systemctl enable nvidia-hibernate.service
sudo systemctl enable nvidia-resume.service
echo "      -> nvidia-suspend/hibernate/resume 服务已启用"
echo ""

# 3. 在 GRUB 中添加 nvidia-drm.modeset=1（如果尚未添加）
echo "[3/4] 检查 GRUB 内核参数 ..."
if grep -q "nvidia-drm.modeset=1" /etc/default/grub; then
    echo "      -> nvidia-drm.modeset=1 已存在于 GRUB 配置中，跳过"
else
    sudo sed -i 's/GRUB_CMDLINE_LINUX_DEFAULT="\(.*\)"/GRUB_CMDLINE_LINUX_DEFAULT="\1 nvidia-drm.modeset=1"/' /etc/default/grub
    echo "      -> 已添加 nvidia-drm.modeset=1 到 GRUB 配置"
fi
sudo update-grub
echo "      -> GRUB 配置已更新"
echo ""

# 4. 更新 initramfs
echo "[4/4] 更新 initramfs ..."
sudo update-initramfs -u
echo "      -> initramfs 已更新"
echo ""

echo "======================================"
echo " 修复完成！请重启电脑使配置生效："
echo ""
echo "   sudo reboot"
echo ""
echo " 重启后可运行以下命令验证："
echo "   cat /proc/driver/nvidia/params | grep PreserveVideoMemory"
echo "   # 应输出: PreserveVideoMemoryAllocations: 1"
echo ""
echo "   cat /proc/cmdline"
echo "   # 应包含: nvidia-drm.modeset=1"
echo "======================================"
