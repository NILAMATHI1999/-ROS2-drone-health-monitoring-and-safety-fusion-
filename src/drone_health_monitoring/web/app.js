const metricCards = [
  ["battery_percentage", "Battery", "%"],
  ["nearest_obstacle_m", "Nearest obstacle", "m"],
  ["speed_mps", "Speed", "m/s"],
  ["braking_distance_m", "Braking distance", "m"],
  ["required_clearance_m", "Required clearance", "m"],
];

function setCardColor(id, color) {
  const element = document.getElementById(id);
  element.classList.remove("green", "yellow", "red", "gray");
  element.classList.add(color || "gray");
}

function valueText(value) {
  if (value === null || value === undefined) {
    return "--";
  }

  return value;
}

function renderMetrics(data) {
  const grid = document.getElementById("metricsGrid");
  const safety = data.safety || {};
  const metrics = data.metrics || {};

  const values = {
    battery_percentage: metrics.battery_percentage,
    nearest_obstacle_m: safety.nearest_obstacle_m ?? metrics.nearest_obstacle_m,
    speed_mps: safety.speed_mps ?? metrics.speed_mps,
    braking_distance_m: safety.braking_distance_m,
    required_clearance_m: safety.required_clearance_m,
  };

  grid.innerHTML = metricCards.map(([key, label, unit]) => `
    <article class="metric-card">
      <div class="metric-label">${label}</div>
      <div class="metric-value">${valueText(values[key])}<span class="metric-unit">${unit}</span></div>
    </article>
  `).join("");
}

function renderHealth(data) {
  const grid = document.getElementById("healthGrid");
  const health = data.health || {};
  const items = Object.values(health).sort((a, b) =>
    a.topic_name.localeCompare(b.topic_name)
  );

  if (!items.length) {
    grid.innerHTML = '<p class="health-meta">Waiting for health status...</p>';
    return;
  }

  grid.innerHTML = items.map(item => `
    <article class="health-tile ${item.color}">
      <div class="health-title">${item.node_name}</div>
      <div class="health-meta">${item.topic_name}</div>
      <div class="health-status">${item.status} / ${item.reason}</div>
      <div class="health-meta">${item.message || ""} ${item.age_s ? `· age ${item.age_s}s` : ""}</div>
    </article>
  `).join("");
}

function renderNetwork(data) {
  const network = data.network || {};
  const linkSpeed = network.link_speed_mbps;
  const ssids = network.available_ssids || [];

  document.getElementById("wifiState").textContent =
    network.wifi_state || "NO DATA";
  document.getElementById("connectedSsid").textContent =
    network.connected_ssid || "--";
  document.getElementById("wifiSignal").textContent =
    linkSpeed === null || linkSpeed === undefined || linkSpeed < 0 ? "--" : `${linkSpeed} Mbps`;
  document.getElementById("availableSsids").textContent =
    ssids.length ? ssids.join("  |  ") : "--";
  document.getElementById("lteOperator").textContent =
    network.lte_operator || "--";
  document.getElementById("lteRat").textContent =
    network.lte_rat || "--";
  document.getElementById("lteRssi").textContent =
    network.lte_rssi || "--";
  document.getElementById("lteRsrp").textContent =
    network.lte_rsrp || "--";
  document.getElementById("lteRsrq").textContent =
    network.lte_rsrq || "--";
  document.getElementById("lteSinr").textContent =
    network.lte_sinr || "--";
  document.getElementById("ltePlmn").textContent =
    network.lte_plmn || "--";
}

function renderEvents(data) {
  const list = document.getElementById("eventList");
  const events = data.events || [];

  if (!events.length) {
    list.innerHTML = '<p class="health-meta">No events yet.</p>';
    return;
  }

  list.innerHTML = events.map(event => `
    <div class="event-row ${event.color}">
      <div>${event.label}</div>
      <div class="event-time">${event.time}</div>
    </div>
  `).join("");
}

function render(data) {
  document.getElementById("connectionText").textContent =
    "Connected to ROS dashboard bridge";
  document.getElementById("updatedAt").textContent =
    new Date().toLocaleTimeString();

  const supervisor = data.supervisor || {};
  document.getElementById("supervisorMode").textContent =
    supervisor.mode || "NO DATA";
  document.getElementById("supervisorReason").textContent =
    supervisor.reason || "NO DATA";
  document.getElementById("supervisorMessage").textContent =
    supervisor.message || "";
  setCardColor("supervisorCard", supervisor.color);

  const safety = data.safety || {};
  document.getElementById("safetyState").textContent =
    safety.state || "NO DATA";
  document.getElementById("safetyReason").textContent =
    safety.reason || "NO DATA";
  setCardColor("safetyCard", safety.color);

  const commandAllowed = Boolean(supervisor.command_allowed);
  document.getElementById("commandAllowed").textContent =
    commandAllowed ? "ALLOWED" : "BLOCKED";
  setCardColor("commandCard", commandAllowed ? "green" : "red");

  renderMetrics(data);
  renderNetwork(data);
  renderHealth(data);
  renderEvents(data);
}

const events = new EventSource("/events");

events.onopen = () => {
  document.getElementById("connectionText").textContent =
    "Connected to ROS dashboard bridge";
  document.getElementById("updatedAt").textContent =
    new Date().toLocaleTimeString();
};

events.onmessage = event => {
  render(JSON.parse(event.data));
};

events.onerror = () => {
  document.getElementById("connectionText").textContent =
    "DASHBOARD DISCONNECTED - live ROS data is not updating";
  document.getElementById("updatedAt").textContent =
    new Date().toLocaleTimeString();

  document.getElementById("supervisorMode").textContent = "STALE";
  document.getElementById("supervisorReason").textContent =
    "DASHBOARD_DISCONNECTED";
  document.getElementById("supervisorMessage").textContent =
    "dashboard bridge is not connected";
  setCardColor("supervisorCard", "gray");

  document.getElementById("safetyState").textContent = "STALE";
  document.getElementById("safetyReason").textContent =
    "DASHBOARD_DISCONNECTED";
  setCardColor("safetyCard", "gray");

  document.getElementById("commandAllowed").textContent = "BLOCKED";
  setCardColor("commandCard", "gray");

  const healthTiles = document.querySelectorAll(".health-tile");
  if (healthTiles.length === 0) {
    document.getElementById("healthGrid").innerHTML = `
      <article class="health-tile gray">
        <div class="health-title">Dashboard bridge</div>
        <div class="health-meta">/events</div>
        <div class="health-status">STALE / DASHBOARD_DISCONNECTED</div>
        <div class="health-meta">dashboard bridge is not connected</div>
      </article>
    `;
  } else {
    healthTiles.forEach(tile => {
      tile.classList.remove("green", "yellow", "red");
      tile.classList.add("gray");

      const status = tile.querySelector(".health-status");
      const metas = tile.querySelectorAll(".health-meta");

      if (status) {
        status.textContent = "STALE / DASHBOARD_DISCONNECTED";
      }

      if (metas.length > 1) {
        metas[1].textContent = "dashboard bridge is not connected";
      }
    });
  }

  document.getElementById("eventList").innerHTML = `
    <div class="event-row gray">
      <div>Dashboard disconnected</div>
      <div class="event-time">${new Date().toLocaleTimeString()}</div>
    </div>
  `;
};
