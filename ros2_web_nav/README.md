
# Nav2 Web GUI (FastAPI + WebSocket)

Bu proje, ROS 2 Nav2 verilerini (map, pose, plan, scan) bir web arayüzünde gösterir ve goal/pause/stop/resume komutlarını HTTP ile gönderir.

## Kurulum (Raspberry Pi 5)
```bash
sudo apt update
python3 -m venv ~/venv-web
source ~/venv-web/bin/activate
pip install fastapi "uvicorn[standard]" websockets pillow
```

Çalıştırma:
```bash
cd ros2_web_nav
source ~/venv-web/bin/activate
uvicorn server:app --host 0.0.0.0 --port 8000 --reload
```
Tarayıcı: `http://<Pi-IP>:8000/`

### systemd servis
`/etc/systemd/system/nav2-web.service`:
```
[Unit]
Description=Nav2 Web GUI (FastAPI)
After=network.target

[Service]
User=pi
WorkingDirectory=/home/pi/ros2_web_nav
Environment=PATH=/home/pi/venv-web/bin
ExecStart=/home/pi/venv-web/bin/uvicorn server:app --host 0.0.0.0 --port 8000
Restart=always

[Install]
WantedBy=multi-user.target
```

Aktifleştirme:
```bash
sudo systemctl daemon-reload
sudo systemctl enable nav2-web
sudo systemctl start nav2-web
```

### Nginx reverse proxy (opsiyonel)
```
server {
  listen 80;
  server_name your.domain.or.pi.ip;
  location / {
    proxy_pass http://127.0.0.1:8000;
    proxy_http_version 1.1;
    proxy_set_header Upgrade $http_upgrade;
    proxy_set_header Connection "upgrade";
    proxy_set_header Host $host;
  }
}
```

### Notlar
- `/map` için Transient Local QoS profili kullanılır.
- Mobil için Service Worker ile PWA yapılabilir.
