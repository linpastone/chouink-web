#!/usr/bin/env bash

set -e

echo "[1/4] 更新套件並安裝 openssh-server 與 curl..."
sudo apt update && sudo apt install -y openssh-server curl

echo "[2/4] 產生缺少的 SSH 主機金鑰..."
sudo ssh-keygen -A

sudo mkdir -p /run/sshd && sudo chmod 0755 /run/sshd

echo "[3/4] 檢查 sshd 設定檔語法..."
sudo sshd -t

echo "[4/4] 啟動並啟用 ssh 服務..."
sudo systemctl enable --now ssh

echo "完成！目前 SSH 狀態與 IP 如下："
systemctl status ssh --no-pager | head -n 5
ip -br a