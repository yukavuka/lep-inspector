#!/usr/bin/env python3
"""Local ROS 2 web dashboard for the LEP inspection SITL project.

Run after sourcing ROS 2 and ros2_ws:
    python3 lep_web_app.py
Open from Windows browser: http://localhost:8000

The app only binds to 127.0.0.1. Kill switch is enabled only while a PX4 SITL
binary is present in the process list. Do not expose this service to a network.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

from flask import Flask, jsonify, render_template_string, request
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import OffboardControlMode, VehicleCommand, VehicleLandDetected, VehicleLocalPosition, VehicleStatus, TrajectorySetpoint
from std_msgs.msg import Bool, String

APP_HOST = "127.0.0.1"
APP_PORT = 8000
CONTROLLER_PATH = Path.home() / "ros2_ws/src/offboard_control/offboard_control/mission_controller.py"
CONTROLLER_LOG = Path.home() / ".ros/lep_web_dashboard_controller.log"

HTML = r'''<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LEP Inspector — панель управления</title>
<style>
:root{color-scheme:dark;--bg:#0b1220;--panel:#121d30;--panel2:#17243a;--line:#263851;--text:#e8eef8;--muted:#91a3bb;--accent:#65b5ff;--green:#43c98b;--yellow:#f4bd4f;--red:#f16e72;--blue:#2788dc}
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 18% 0%,#142844 0%,var(--bg) 42%);color:var(--text);font:14px/1.45 Inter,Segoe UI,Arial,sans-serif}
.wrap{max-width:1440px;margin:0 auto;padding:24px}.top{display:flex;align-items:center;justify-content:space-between;gap:16px;margin-bottom:20px}.brand{display:flex;gap:14px;align-items:center}.logo{width:44px;height:44px;border-radius:13px;background:linear-gradient(135deg,#3b9dea,#2359ad);display:grid;place-items:center;font-size:23px;box-shadow:0 10px 24px #0005}.title{font-size:22px;font-weight:750;letter-spacing:.2px}.subtitle{color:var(--muted);font-size:12px}.pill{border:1px solid var(--line);border-radius:999px;padding:7px 12px;color:var(--muted);font-size:12px}.grid{display:grid;grid-template-columns:1.05fr 1.65fr;gap:16px}.panel{background:linear-gradient(180deg,#142138ee,#101a2bee);border:1px solid var(--line);border-radius:18px;padding:18px;box-shadow:0 12px 30px #0002}.panel h2{margin:0 0 14px;font-size:15px;letter-spacing:.2px}.left{display:grid;gap:16px;align-content:start}.statusgrid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px}.stat{padding:12px;border:1px solid var(--line);border-radius:12px;background:#0d1728}.stat .k{color:var(--muted);font-size:11px;text-transform:uppercase;letter-spacing:.6px}.stat .v{font-size:16px;font-weight:700;margin-top:4px}.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:7px;background:#65758a}.dot.ok{background:var(--green);box-shadow:0 0 9px #43c98b88}.dot.warn{background:var(--yellow)}.dot.bad{background:var(--red)}
.buttons{display:grid;grid-template-columns:1fr 1fr;gap:9px}.btn{border:0;border-radius:11px;padding:12px 14px;color:#fff;font-weight:700;cursor:pointer;transition:.15s;min-height:44px}.btn:hover:not(:disabled){filter:brightness(1.12);transform:translateY(-1px)}.btn:disabled{opacity:.35;cursor:not-allowed}.start{background:linear-gradient(135deg,#218eeb,#1768bd)}.stop{background:linear-gradient(135deg,#bd8630,#956016)}.kill{grid-column:1/-1;background:linear-gradient(135deg,#cb4b52,#922f3c);border:1px solid #e47b82}.help{font-size:12px;color:var(--muted);margin:10px 0 0}.notice{border-left:3px solid var(--yellow);padding:9px 11px;background:#4a391522;border-radius:7px;color:#e8cc8e;font-size:12px;margin-top:12px}.missionline{padding:12px;border-radius:12px;background:#0d1728;border:1px solid var(--line);min-height:49px}.missionline strong{color:var(--accent)}
.mapbox{position:relative;background:#0b1525;border:1px solid var(--line);border-radius:14px;overflow:hidden}.mapbox svg{width:100%;height:370px;display:block}.mapnote{padding:10px 13px;border-top:1px solid var(--line);color:var(--muted);font-size:12px}.legend{display:flex;flex-wrap:wrap;gap:14px;color:var(--muted);font-size:12px;margin-top:10px}.leg{display:flex;align-items:center;gap:6px}.swatch{width:9px;height:9px;border-radius:50%;display:inline-block}
.tablewrap{overflow:auto;border:1px solid var(--line);border-radius:12px}table{width:100%;border-collapse:collapse;min-width:620px}th,td{text-align:left;padding:10px 12px;border-bottom:1px solid #26385188;font-size:12px}th{color:var(--muted);font-weight:600;background:#0d1728;position:sticky;top:0}tr:last-child td{border-bottom:0}.colorcell{display:flex;align-items:center;gap:8px}.colorcircle{width:10px;height:10px;border-radius:50%;border:1px solid #ffffff44;display:inline-block}.state{padding:3px 8px;border-radius:99px;background:#1a2a40;color:#bed0e5;white-space:nowrap}.empty{padding:24px;text-align:center;color:var(--muted)}.towerchips{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}.towerchip{border:1px solid var(--line);border-radius:10px;padding:8px 10px;background:#0d1728;font-size:12px}.foot{color:#657890;text-align:center;padding:20px;font-size:11px}
@media(max-width:900px){.grid{grid-template-columns:1fr}.wrap{padding:13px}.top{align-items:flex-start;flex-direction:column}.mapbox svg{height:300px}}
</style>
</head>
<body><div class="wrap">
<header class="top"><div class="brand"><div class="logo">⌁</div><div><div class="title">LEP Inspector</div><div class="subtitle">ROS 2 · PX4 SITL · Gazebo · результаты обследования</div></div></div><div class="pill" id="connection">Подключение к ROS 2…</div></header>
<div class="grid">
<section class="left">
 <div class="panel"><h2>Состояние системы</h2><div class="statusgrid">
  <div class="stat"><div class="k">PX4</div><div class="v" id="px4"><span class="dot"></span>Нет данных</div></div>
  <div class="stat"><div class="k">ARM</div><div class="v" id="arm"><span class="dot"></span>Нет данных</div></div>
  <div class="stat"><div class="k">Навигационный режим</div><div class="v" id="mode">—</div></div>
  <div class="stat"><div class="k">Посадка</div><div class="v" id="landed">Не подтверждена</div></div>
  <div class="stat"><div class="k">Failsafe</div><div class="v" id="failsafe">—</div></div>
  <div class="stat"><div class="k">Позиция PX4 (N/E/D)</div><div class="v" id="position">—</div></div>
 </div><div style="height:12px"></div><h2>Состояние миссии</h2><div class="missionline" id="mission">Ожидание данных…</div></div>
 <div class="panel"><h2>Управление миссией</h2><div class="buttons">
  <button class="btn start" id="start" onclick="action('start')">▶ Старт</button>
  <button class="btn stop" id="stop" onclick="action('stop')">■ Стоп · посадка</button>
  <button class="btn kill" id="kill" onclick="action('kill')">⚠ KILL SWITCH · принудительный дизарм</button>
 </div><div class="help">«Старт» проверяет готовность PX4, автоматически включает Offboard, выполняет ARM и отправляет /mission/start. «Стоп» прерывает маршрут и запрашивает AUTO_LAND в текущей точке.</div><div class="notice">KILL SWITCH немедленно снимает ARM. В воздухе это прекращает тягу и может привести к падению. Использовать только как аварийный выключатель в Gazebo SITL.</div></div>
</section>
<section class="panel"><h2>2D-карта обследования · aruco_map</h2><div class="mapbox"><svg id="map" viewBox="0 0 820 370" role="img" aria-label="Карта опор и положения дрона"></svg><div class="mapnote" id="mapnote">Ожидание координат из /insulators.base_center</div></div><div class="legend"><span class="leg"><i class="swatch" style="background:#52b7ff"></i>Опора</span><span class="leg"><i class="swatch" style="background:#7de0b0"></i>Дрон (ArUco)</span><span class="leg">Схема четырёх проводов между измеренными опорами — условная</span></div><div class="towerchips" id="towerchips"></div></section>
</div>
<div class="panel" style="margin-top:16px"><h2>Результаты обследования · /insulators</h2><div class="tablewrap"><table><thead><tr><th>Опора</th><th>Координаты основания (x, y), м</th><th>№ изолятора</th><th>Цвет</th><th>Состояние</th><th>Уверенность</th></tr></thead><tbody id="results"><tr><td colspan="6" class="empty">Пока нет сообщений в /insulators</td></tr></tbody></table></div></div>
<div class="foot">Локальная панель управления. Не публикуйте порт в интернет. Состояния и результаты поступают из ROS 2, координаты опор не подменяются эталонными данными.</div>
</div>
<script>
const $=id=>document.getElementById(id);
function esc(v){return String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));}
function dotLabel(text,kind){return `<span class="dot ${kind||''}"></span>${esc(text)}`}
function fmt(v){return Number.isFinite(v)?v.toFixed(2):'—'}
async function action(name){
 let promptText={start:'Проверить готовность PX4, автоматически включить Offboard и ARM, затем запустить маршрут? Запускай только при свободной симуляции и готовности наблюдать весь полёт.',stop:'Прервать миссию и запросить AUTO_LAND в текущей точке?',kill:'ВНИМАНИЕ: немедленно снять ARM? В воздухе дрон потеряет тягу. Только для аварийной остановки в Gazebo SITL.'}[name];
 if(!confirm(promptText))return;
 try{let r=await fetch('/api/'+name,{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});let d=await r.json();if(!r.ok||!d.ok)alert(d.error||'Команда не выполнена');else alert(d.message||'Команда отправлена');await refresh();}catch(e){alert('Нет связи с приложением: '+e)}
}
function mapDraw(state){
 const svg=$('map'); const W=820,H=370,pad=58;
 const towers=Object.values(state.towers||{}).sort((a,b)=>a.tower_id.localeCompare(b.tower_id,undefined,{numeric:true}));
 const valid=towers.filter(t=>Number.isFinite(t.x)&&Number.isFinite(t.y));
 const drone=state.drone_pose;
 const points=[...valid.map(t=>({x:t.x,y:t.y})),...(drone&&Number.isFinite(drone.x)&&Number.isFinite(drone.y)?[{x:drone.x,y:drone.y}]:[])];
 let minX=-1,maxX=1,minY=-1,maxY=1;
 if(points.length){minX=Math.min(...points.map(p=>p.x));maxX=Math.max(...points.map(p=>p.x));minY=Math.min(...points.map(p=>p.y));maxY=Math.max(...points.map(p=>p.y));}
 let dx=Math.max(maxX-minX,2),dy=Math.max(maxY-minY,2);minX-=dx*.18;maxX+=dx*.18;minY-=dy*.18;maxY+=dy*.18;
 const sx=x=>pad+(x-minX)/(maxX-minX)*(W-2*pad);
 const sy=y=>H-pad-(y-minY)/(maxY-minY)*(H-2*pad);
 let out='';
 for(let i=0;i<=6;i++){let x=pad+i*(W-2*pad)/6,y=pad+i*(H-2*pad)/6;out+=`<line x1="${x}" y1="${pad}" x2="${x}" y2="${H-pad}" stroke="#263851" stroke-width="1"/><line x1="${pad}" y1="${y}" x2="${W-pad}" y2="${y}" stroke="#263851" stroke-width="1"/>`;}
 out+=`<path d="M ${pad} ${H-pad} L ${W-pad} ${H-pad}" stroke="#61758f"/><path d="M ${pad} ${H-pad} L ${pad} ${pad}" stroke="#61758f"/><text x="${W-pad}" y="${H-18}" fill="#91a3bb" font-size="11" text-anchor="end">X, м</text><text x="16" y="${pad}" fill="#91a3bb" font-size="11">Y, м</text>`;
 if(valid.length>=2){for(let i=0;i<valid.length-1;i++){let a=valid[i],b=valid[i+1];for(let off=-4;off<=4;off+=2){out+=`<line x1="${sx(a.x)}" y1="${sy(a.y)+off}" x2="${sx(b.x)}" y2="${sy(b.y)+off}" stroke="#667c99" stroke-width="1.3" opacity=".8"/>`;}}}
 for(const t of valid){let x=sx(t.x),y=sy(t.y);out+=`<circle cx="${x}" cy="${y}" r="10" fill="#2788dc" stroke="#bde3ff" stroke-width="2"/><text x="${x+14}" y="${y-11}" fill="#e8eef8" font-size="12">${esc(t.tower_id)}</text>`;}
 if(drone&&Number.isFinite(drone.x)&&Number.isFinite(drone.y)){let x=sx(drone.x),y=sy(drone.y);out+=`<circle cx="${x}" cy="${y}" r="7" fill="#43c98b" stroke="#d5ffea" stroke-width="2"/><text x="${x+12}" y="${y+17}" fill="#9de8c5" font-size="11">Дрон</text>`;}
 if(!valid.length){out+=`<text x="410" y="174" text-anchor="middle" fill="#91a3bb" font-size="16">Нет координат опор в /insulators</text><text x="410" y="199" text-anchor="middle" fill="#647993" font-size="12">base_center.x/y = null — карту с позициями пока построить нельзя</text>`;}
 svg.innerHTML=out;
 $('mapnote').textContent=valid.length?`На карте ${valid.length} опор с координатами из /insulators.${valid.length<3?' Остальные пока без координат.':''}`:'Позиции опор не подставляются из lep-reference.json: нужны измеренные координаты из /insulators.';
 $('towerchips').innerHTML=towers.length?towers.map(t=>`<div class="towerchip"><b>${esc(t.tower_id)}</b> · ${Number.isFinite(t.x)&&Number.isFinite(t.y)?`(${fmt(t.x)}, ${fmt(t.y)}) м`:'координаты не получены'} · ${Object.keys(t.insulators||{}).length}/4 изоляторов</div>`).join(''):'<div class="towerchip">Опоры ещё не обнаружены</div>';
}
function render(s){
 $('connection').textContent=s.ros_ok?'ROS 2 подключён':'Нет данных ROS 2';
 $('px4').innerHTML=dotLabel(s.px4?'Подключён':'Нет телеметрии',s.px4?'ok':'bad');
 $('arm').innerHTML=dotLabel(s.armed?'Armed':'Disarmed',s.armed?'ok':'warn');
 $('mode').textContent=s.nav_label||'—';
 $('landed').innerHTML=dotLabel(s.landed===true?'Приземлился':s.landed===false?'В воздухе':'Нет данных',s.landed===true?'ok':s.landed===false?'warn':'');
 $('failsafe').innerHTML=dotLabel(s.failsafe?'АКТИВЕН':'Нет',s.failsafe?'bad':'ok');
 $('position').textContent=s.position?`${fmt(s.position.n)} / ${fmt(s.position.e)} / ${fmt(s.position.d)}`:'—';
 $('mission').innerHTML=`<strong>${esc(s.mission_status||'Ожидание статуса миссии')}</strong>`;
 $('start').disabled=!!s.armed || ['Автоматическая посадка PX4','Посадка подтверждена PX4','Миссия остановлена из-за потери безопасных условий'].includes(s.mission_status);
 $('stop').disabled=!s.armed;
 $('kill').disabled=!s.is_sitl || !s.armed;
 $('kill').title=s.is_sitl?'Аварийный force-disarm для PX4 SITL':'Kill switch доступен только при обнаруженном PX4 SITL';
 const rows=[];
 for(const t of Object.values(s.towers||{}).sort((a,b)=>a.tower_id.localeCompare(b.tower_id,undefined,{numeric:true}))){
  for(const [num,item] of Object.entries(t.insulators||{}).sort((a,b)=>Number(a[0])-Number(b[0]))){
   const states={healthy:'Исправен',wear:'Износ',defect:'Дефект'};const color=item.color||'unknown';const colors={black:'#111820',brown:'#9b6538',red:'#e24d55'};
   rows.push(`<tr><td><b>${esc(t.tower_id)}</b></td><td>${Number.isFinite(t.x)&&Number.isFinite(t.y)?`${fmt(t.x)}, ${fmt(t.y)}`:'<span style="color:#f4bd4f">нет координат</span>'}</td><td>${esc(num)}</td><td><span class="colorcell"><i class="colorcircle" style="background:${colors[color]||'#7b8797'}"></i>${esc(color)}</span></td><td><span class="state">${esc(states[item.state]||item.state||'—')}</span></td><td>${Number.isFinite(item.confidence)?Math.round(item.confidence*100)+'%':'—'}</td></tr>`);
  }
 }
 $('results').innerHTML=rows.length?rows.join(''):'<tr><td colspan="6" class="empty">Пока нет сообщений в /insulators</td></tr>';
 mapDraw(s);
}
async function refresh(){try{const r=await fetch('/api/state',{cache:'no-store'});render(await r.json());}catch(e){$('connection').textContent='Ошибка подключения';}}
refresh();setInterval(refresh,1000);
</script></body></html>'''


class LepDashboardNode(Node):
    def __init__(self):
        super().__init__("lep_web_dashboard")
        self.lock = threading.RLock()
        self.start_lock = threading.Lock()
        self.towers: dict[str, dict[str, Any]] = {}
        self.mission_status = "Ожидание статуса миссии"
        self.px4_status: dict[str, Any] | None = None
        self.position: dict[str, float] | None = None
        self.landed: bool | None = None
        self.drone_pose: dict[str, float] | None = None
        self.last_px4_time: float | None = None
        self.last_pos_time: float | None = None
        self.last_insulators_time: float | None = None
        self.last_mission_time: float | None = None
        self.last_setpoint_time: float | None = None
        self.first_offboard_mode_time: float | None = None
        self.last_offboard_mode_time: float | None = None

        command_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # offboard_heartbeat publishes TrajectorySetpoint with VOLATILE QoS;
        # use a compatible subscription rather than requesting TRANSIENT_LOCAL.
        setpoint_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.start_pub = self.create_publisher(Bool, "/mission/start", 10)
        self.abort_pub = self.create_publisher(Bool, "/mission/abort", 10)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", command_qos
        )

        self.create_subscription(String, "/insulators", self.insulators_cb, 10)
        self.create_subscription(String, "/mission/status", self.mission_cb, 10)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self.status_cb, command_qos)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self.position_cb, command_qos)
        self.create_subscription(VehicleLandDetected, "/fmu/out/vehicle_land_detected", self.land_cb, command_qos)
        self.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self.setpoint_cb, setpoint_qos)
        self.create_subscription(OffboardControlMode, "/fmu/in/offboard_control_mode", self.offboard_mode_cb, setpoint_qos)
        self.create_subscription(PoseStamped, "/aruco/pose", self.aruco_cb, 10)

    def insulators_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
            tower_id = str(payload.get("tower_id", "")).strip()
            if not tower_id:
                return
            center = payload.get("base_center") or {}
            x, y = center.get("x"), center.get("y")
            with self.lock:
                record = self.towers.setdefault(tower_id, {
                    "tower_id": tower_id, "x": None, "y": None,
                    "insulators": {}, "front_visible": False,
                    "last_seen": None,
                })
                if is_number(x) and is_number(y):
                    record["x"], record["y"] = float(x), float(y)
                record["front_visible"] = bool(payload.get("front_visible", True))
                for item in payload.get("insulators", []):
                    if not isinstance(item, dict) or item.get("number") is None:
                        continue
                    number = str(item["number"])
                    record["insulators"][number] = {
                        "number": number,
                        "color": item.get("color"),
                        "state": item.get("state"),
                        "confidence": to_float_or_none(item.get("confidence")),
                    }
                record["last_seen"] = time.time()
                self.last_insulators_time = time.monotonic()
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"Некорректное сообщение /insulators: {exc}")

    def mission_cb(self, msg: String):
        with self.lock:
            self.mission_status = msg.data
            self.last_mission_time = time.monotonic()

    def status_cb(self, msg: VehicleStatus):
        with self.lock:
            self.px4_status = {
                "arming_state": int(msg.arming_state),
                "nav_state": int(msg.nav_state),
                "failsafe": bool(msg.failsafe),
                "pre_flight_checks_pass": bool(msg.pre_flight_checks_pass),
            }
            self.last_px4_time = time.monotonic()

    def position_cb(self, msg: VehicleLocalPosition):
        if not (msg.xy_valid and msg.z_valid):
            return
        with self.lock:
            self.position = {"n": float(msg.x), "e": float(msg.y), "d": float(msg.z)}
            self.last_pos_time = time.monotonic()

    def land_cb(self, msg: VehicleLandDetected):
        with self.lock:
            self.landed = bool(msg.landed)

    def setpoint_cb(self, msg: TrajectorySetpoint):
        try:
            if len(msg.position) != 3 or not all(math.isfinite(float(v)) for v in msg.position):
                return
        except (TypeError, ValueError):
            return
        with self.lock:
            self.last_setpoint_time = time.monotonic()

    def offboard_mode_cb(self, msg: OffboardControlMode):
        now = time.monotonic()
        with self.lock:
            if self.last_offboard_mode_time is None or now - self.last_offboard_mode_time > 0.6:
                self.first_offboard_mode_time = now
            self.last_offboard_mode_time = now

    def aruco_cb(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != "aruco_map":
            return
        with self.lock:
            self.drone_pose = {
                "x": float(msg.pose.position.x),
                "y": float(msg.pose.position.y),
            }

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            px4 = dict(self.px4_status) if self.px4_status else None
            pos = dict(self.position) if self.position else None
            towers = json.loads(json.dumps(self.towers))
            landed = self.landed
            drone_pose = dict(self.drone_pose) if self.drone_pose else None
            mission_status = self.mission_status
            px4_age = time.monotonic() - self.last_px4_time if self.last_px4_time else None
            pos_age = time.monotonic() - self.last_pos_time if self.last_pos_time else None
            ins_age = time.monotonic() - self.last_insulators_time if self.last_insulators_time else None
            mission_age = time.monotonic() - self.last_mission_time if self.last_mission_time else None
            setpoint_age = time.monotonic() - self.last_setpoint_time if self.last_setpoint_time else None
        armed = bool(px4 and px4["arming_state"] == VehicleStatus.ARMING_STATE_ARMED)
        nav = px4["nav_state"] if px4 else None
        labels = {4: "AUTO_LOITER", 14: "OFFBOARD"}
        try:
            land_mode = int(VehicleStatus.NAVIGATION_STATE_AUTO_LAND)
            labels[land_mode] = "AUTO_LAND"
        except Exception:
            pass
        return {
            "ros_ok": True,
            "px4": bool(px4 and px4_age is not None and px4_age < 15.0),
            "armed": armed,
            "arming_state": px4["arming_state"] if px4 else None,
            "nav_state": nav,
            "nav_label": labels.get(nav, f"nav_state={nav}" if nav is not None else "—"),
            "failsafe": bool(px4 and px4["failsafe"]),
            "pre_flight_checks_pass": bool(px4 and px4["pre_flight_checks_pass"]),
            "landed": landed,
            "position": pos,
            "drone_pose": drone_pose,
            "mission_status": mission_status if mission_age is None or mission_age < 30 else "Нет свежего статуса миссии",
            "towers": towers,
            "is_sitl": is_sitl_running(),
            "ages_s": {"px4": px4_age, "position": pos_age, "insulators": ins_age, "trajectory_setpoint": setpoint_age},
        }

    def publish_start(self, value: bool = True):
        msg = Bool(); msg.data = bool(value)
        self.start_pub.publish(msg)

    def publish_stop(self):
        msg = Bool(); msg.data = True
        self.abort_pub.publish(msg)

    def send_mode(self, main_mode: float, sub_mode: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        msg.param1 = 1.0  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        msg.param2 = float(main_mode)
        msg.param3 = float(sub_mode)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.confirmation = 0
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def send_arm(self):
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 1.0  # ARM; normal disarm is not requested here.
        msg.param2 = 0.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.confirmation = 0
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def send_auto_land(self):
        # PX4 custom main AUTO=4, submode LAND=6; used only as fallback.
        self.send_mode(4.0, 6.0)

    def validate_start_preconditions(self) -> tuple[bool, str]:
        state = self.snapshot()
        if not state.get("is_sitl"):
            return False, "Не подтверждены одновременно PX4 SITL и Gazebo. Запуск заблокирован."
        if not state.get("px4"):
            return False, "Нет свежего состояния PX4. Проверь MicroXRCEAgent и PX4."
        ages = state.get("ages_s", {})
        if ages.get("px4") is None or ages["px4"] > 12.0:
            return False, "Состояние PX4 устарело (старше 12 секунд)."
        if ages.get("position") is None or ages["position"] > 1.5:
            return False, "Нет свежей позиционной телеметрии PX4."
        if state.get("landed") is not True:
            return False, "PX4 не подтвердил landed=true. Старт заблокирован."
        if state.get("armed"):
            return False, "PX4 уже Armed. Повторный запуск запрещён."
        if state.get("failsafe"):
            return False, "PX4 находится в Failsafe. Запуск заблокирован."
        if not state.get("pre_flight_checks_pass"):
            return False, "PX4 не подтвердил успешные предполётные проверки."
        allowed_nav = {
            int(VehicleStatus.NAVIGATION_STATE_AUTO_LOITER),
            int(VehicleStatus.NAVIGATION_STATE_OFFBOARD),
        }
        if state.get("nav_state") not in allowed_nav:
            return False, f"Неожиданный режим PX4 nav_state={state.get('nav_state')}. Разрешены AUTO_LOITER и OFFBOARD."

        try:
            names = ros_node_names()
        except RuntimeError as exc:
            return False, str(exc)
        if names.count("/offboard_heartbeat") != 1:
            return False, "Нужна ровно одна запущенная нода /offboard_heartbeat."
        if names.count("/mission_controller") > 1:
            return False, "Найдено несколько /mission_controller. Удали дубликаты."
        if names.count("/mission_controller") == 1:
            waiting_states = {"Ожидание статуса миссии", "Ожидание готовности PX4"}
            if state.get("mission_status") not in waiting_states:
                return False, f"Контроллер уже не в состоянии ожидания: {state.get('mission_status')}. Перезапусти его только после завершённой посадки."
        if self.count_publishers("/fmu/in/offboard_control_mode") < 1:
            return False, "Нет publisher на /fmu/in/offboard_control_mode от offboard_heartbeat."
        if self.count_subscribers("/fmu/in/offboard_control_mode") < 1:
            return False, "PX4 не подписан на /fmu/in/offboard_control_mode."
        if self.count_publishers("/fmu/in/trajectory_setpoint") < 1:
            return False, "Нет publisher на /fmu/in/trajectory_setpoint от offboard_heartbeat."
        if self.count_subscribers("/fmu/in/trajectory_setpoint") < 1:
            return False, "PX4 не подписан на /fmu/in/trajectory_setpoint."
        return True, "Предполётные проверки пройдены."

    def _wait_for_px4(self, predicate, timeout_s: float, description: str) -> tuple[bool, dict[str, Any]]:
        deadline = time.monotonic() + timeout_s
        last_state = self.snapshot()
        while time.monotonic() < deadline:
            last_state = self.snapshot()
            ages = last_state.get("ages_s", {})
            status_fresh = ages.get("px4") is not None and ages["px4"] <= 12.0
            if status_fresh:
                if last_state.get("failsafe"):
                    return False, last_state
                if predicate(last_state):
                    return True, last_state
            time.sleep(0.1)
        return False, last_state

    def _wait_for_offboard_stream(self, timeout_s: float = 4.0) -> bool:
        # PX4 requires a continuous OffboardControlMode proof-of-life stream
        # for at least one second before Offboard can be engaged.
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            now = time.monotonic()
            with self.lock:
                first = self.first_offboard_mode_time
                last = self.last_offboard_mode_time
            if first is not None and last is not None and now - last <= 0.3 and now - first >= 1.1:
                return True
            time.sleep(0.1)
        return False

    def _wait_for_fresh_setpoint(self, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                age = time.monotonic() - self.last_setpoint_time if self.last_setpoint_time else None
            if age is not None and age <= 1.5:
                return True
            time.sleep(0.1)
        return False

    def start_sequence(self) -> tuple[bool, str]:
        """One-button sequence: validate, Offboard, fresh setpoint, ARM, mission start."""
        if not self.start_lock.acquire(blocking=False):
            return False, "Запуск уже выполняется. Дождись результата первой команды."
        try:
            ok, reason = self.validate_start_preconditions()
            if not ok:
                return False, reason

            # Do not arm unless the mission controller has actually discovered
            # the dashboard's /mission/start publisher.
            subscriber_deadline = time.monotonic() + 5.0
            while time.monotonic() < subscriber_deadline and self.count_subscribers("/mission/start") < 1:
                time.sleep(0.1)
            if self.count_subscribers("/mission/start") < 1:
                return False, "mission_controller не подписался на /mission/start. ARM не отправлялся."

            if not self._wait_for_offboard_stream(4.0):
                return False, (
                    "Offboard heartbeat не подтверждён непрерывно в течение 1 секунды. "
                    "Проверь offboard_heartbeat; режим и ARM не запрашивались."
                )

            state = self.snapshot()
            nav_offboard = int(VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            if state.get("nav_state") != nav_offboard:
                self.send_mode(6.0, 0.0)  # PX4 custom main mode OFFBOARD=6.
                confirmed, after_mode = self._wait_for_px4(
                    lambda s: s.get("nav_state") == nav_offboard,
                    18.0,
                    "Offboard",
                )
                if not confirmed:
                    return False, (
                        "PX4 не подтвердил переход в Offboard за 18 секунд. "
                        f"Последний nav_state={after_mode.get('nav_state')}. ARM не отправлялся."
                    )

            # OffboardControlMode is advertised before mode switch. After PX4
            # enters Offboard, also require a fresh finite TrajectorySetpoint
            # from offboard_heartbeat before sending ARM.
            if not self._wait_for_fresh_setpoint(5.0):
                return False, (
                    "PX4 вошёл в Offboard, но свежая позиционная команда "
                    "TrajectorySetpoint от offboard_heartbeat не появилась. ARM не отправлялся."
                )

            # Send the route request before arming: the controller will wait for
            # the heartbeat's initial 0.5 m hover to stabilise before moving.
            self.publish_start(True)
            time.sleep(0.25)
            self.send_arm()
            armed_value = int(VehicleStatus.ARMING_STATE_ARMED)
            confirmed, after_arm = self._wait_for_px4(
                lambda s: s.get("armed") is True and s.get("arming_state") == armed_value,
                18.0,
                "ARM",
            )
            if not confirmed:
                # Cancel an unconsumed start request so a later manual ARM cannot
                # unexpectedly launch an old request.
                self.publish_start(False)
                return False, (
                    "PX4 не подтвердил ARM за 18 секунд. "
                    f"Последний arming_state={after_arm.get('arming_state')}. "
                    "Маршрут отменён; проверь preflight и PX4 commander status."
                )

            if after_arm.get("failsafe") or after_arm.get("nav_state") != nav_offboard:
                self.publish_start(False)
                return False, "После ARM PX4 потерял Offboard или вошёл в Failsafe. Запрос маршрута отменён."

            return True, (
                "PX4 подтвердил Offboard и ARM. Команда /mission/start отправлена; "
                "контроллер начнёт маршрут после стабилизации начального зависания."
            )
        finally:
            self.start_lock.release()

    def send_force_disarm(self):
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 0.0
        msg.param2 = 21196.0  # PX4/MAVLink force-disarm magic value.
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)


def is_number(value: Any) -> bool:
    try:
        return value is not None and math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def to_float_or_none(value: Any):
    return float(value) if is_number(value) else None


def is_sitl_running() -> bool:
    try:
        result = subprocess.run(
            ["ps", "-eo", "args="], capture_output=True, text=True, timeout=2, check=False
        )
        return "px4_sitl_default/bin/px4" in result.stdout and "gz sim" in result.stdout
    except Exception:
        return False


def ros_node_names() -> list[str]:
    try:
        result = subprocess.run(
            ["ros2", "node", "list"], capture_output=True, text=True, timeout=5, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"Не удалось проверить ROS-граф: {exc}") from exc
    if result.returncode != 0:
        raise RuntimeError("Команда ros2 node list завершилась с ошибкой. Проверь source ROS 2.")
    return [line.strip() for line in result.stdout.splitlines() if line.strip().startswith("/")]


def controller_node_count() -> int:
    try:
        result = subprocess.run(
            ["ros2", "node", "list"], capture_output=True, text=True, timeout=5, check=False
        )
        return sum(1 for line in result.stdout.splitlines() if line.strip() == "/mission_controller")
    except Exception:
        return 0


def start_controller_if_missing() -> tuple[bool, str]:
    count = controller_node_count()
    if count > 1:
        return False, "Обнаружено несколько /mission_controller. Сначала останови дубликаты."
    if count == 1:
        return True, "Контроллер миссии уже запущен."
    if not CONTROLLER_PATH.is_file():
        return False, f"Не найден файл контроллера: {CONTROLLER_PATH}"
    CONTROLLER_LOG.parent.mkdir(parents=True, exist_ok=True)
    log_file = CONTROLLER_LOG.open("a", encoding="utf-8")
    try:
        subprocess.Popen(
            [sys.executable, str(CONTROLLER_PATH)],
            stdout=log_file,
            stderr=subprocess.STDOUT,
            env=os.environ.copy(),
            start_new_session=True,
        )
    finally:
        log_file.close()
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        time.sleep(0.5)
        count = controller_node_count()
        if count == 1:
            return True, "ROS-нода mission_controller запущена."
        if count > 1:
            return False, "После запуска обнаружены дубликаты /mission_controller."
    return False, "Не удалось подтвердить запуск mission_controller. Проверь ~/.ros/lep_web_dashboard_controller.log"


ros_node: LepDashboardNode | None = None
app = Flask(__name__)


@app.get("/")
def index():
    return render_template_string(HTML)


@app.get("/api/state")
def api_state():
    if ros_node is None:
        return jsonify({"ros_ok": False, "error": "ROS node is not initialized"}), 503
    return jsonify(ros_node.snapshot())


@app.post("/api/start")
def api_start():
    if ros_node is None:
        return jsonify(ok=False, error="ROS 2 node не запущена"), 503
    ok, reason = ros_node.validate_start_preconditions()
    if not ok:
        return jsonify(ok=False, error=reason), 409
    ok, message = start_controller_if_missing()
    if not ok:
        return jsonify(ok=False, error=message), 409
    time.sleep(0.7)  # allow DDS subscription discovery after auto-launch
    ok, message = ros_node.start_sequence()
    if not ok:
        return jsonify(ok=False, error=message), 409
    return jsonify(ok=True, message=message)


@app.post("/api/stop")
def api_stop():
    if ros_node is None:
        return jsonify(ok=False, error="ROS 2 node не запущена"), 503
    state = ros_node.snapshot()
    if not state.get("armed"):
        return jsonify(ok=False, error="PX4 сейчас Disarmed; активную посадку запрашивать не нужно."), 409
    if controller_node_count() == 1:
        ros_node.publish_stop()
        return jsonify(ok=True, message="Запрошена посадка через mission_controller: PX4 AUTO_LAND в текущей точке. Следи за landed=true и Disarmed.")
    ros_node.send_auto_land()
    return jsonify(ok=True, message="Контроллер миссии не найден; отправлен прямой запрос PX4 AUTO_LAND. Следи за landed=true и Disarmed.")


@app.post("/api/kill")
def api_kill():
    if ros_node is None:
        return jsonify(ok=False, error="ROS 2 node не запущена"), 503
    if not is_sitl_running():
        return jsonify(ok=False, error="KILL SWITCH заблокирован: не подтверждён PX4 SITL + Gazebo."), 403
    state = ros_node.snapshot()
    if not state.get("armed"):
        return jsonify(ok=True, message="PX4 уже Disarmed; команда не отправлялась.")
    ros_node.send_force_disarm()
    return jsonify(ok=True, message="Отправлена команда FORCE DISARM для PX4 SITL. В воздухе тяга прекратится немедленно.")


def main():
    global ros_node
    rclpy.init()
    ros_node = LepDashboardNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()
    print("LEP dashboard is available at http://localhost:8000", flush=True)
    print(f"Controller path: {CONTROLLER_PATH}", flush=True)
    try:
        app.run(host=APP_HOST, port=APP_PORT, debug=False, threaded=True)
    finally:
        if ros_node is not None:
            ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
