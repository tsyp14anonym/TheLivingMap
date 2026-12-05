#!/usr/bin/env bash
# Commande de pilotage du LiDAR TG30 (service systemd "lidar-tg30").
SVC=lidar-tg30
CONF="$HOME/lidar-tg30/config.env"
HTTP_PORT=8080
[ -r "$CONF" ] && . "$CONF"

url() {
  local ip
  ip=$(hostname -I 2>/dev/null | awk '{print $1}')
  echo "Affichage : http://$(hostname).local:${HTTP_PORT}  ou  http://${ip}:${HTTP_PORT}"
}

case "${1:-}" in
  start)   sudo systemctl start "$SVC" && sleep 3; systemctl --no-pager --lines=0 status "$SVC" | head -n 3; url ;;
  stop)    sudo systemctl stop "$SVC" && echo "LiDAR et affichage arrêtés." ;;
  restart) sudo systemctl restart "$SVC" && echo "Redémarré."; url ;;
  status)
    systemctl --no-pager --lines=0 status "$SVC" | head -n 4
    echo "Démarrage auto : $(systemctl is-enabled "$SVC" 2>/dev/null)"
    curl -s --max-time 3 "http://127.0.0.1:${HTTP_PORT}/api/stats" | python3 -m json.tool 2>/dev/null || echo "(serveur web injoignable)"
    url ;;
  logs)    journalctl -u "$SVC" -n 60 -f ;;
  enable)  sudo systemctl enable "$SVC" && echo "Démarrage automatique activé." ;;
  disable) sudo systemctl disable "$SVC" && echo "Démarrage automatique désactivé." ;;
  url)     url ;;
  *)
    cat <<EOF
Usage : lidar-tg30 <commande>
  start    démarrer le LiDAR et l'affichage web
  stop     tout arrêter (le moteur du LiDAR s'arrête)
  restart  redémarrer
  status   état, fréquence, erreurs, mémoire
  logs     journal en direct (Ctrl+C pour quitter)
  enable   activer le démarrage automatique au boot
  disable  désactiver le démarrage automatique
  url      afficher l'adresse de visualisation
Réglages : $CONF  (puis : lidar-tg30 restart)
EOF
    ;;
esac
