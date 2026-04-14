#pragma once

const char *HTML_PAGE = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset='utf-8'>
<title>Stiffness Tester</title>
<script src='https://cdn.jsdelivr.net/npm/chart.js'></script>
<style>
body{font-family:Arial,sans-serif;margin:20px;background:#1a1a2e;color:#eee;}
h1{color:#e94560;}
.stats{display:flex;flex-wrap:wrap;gap:15px;margin:10px 0;}
.stat{background:#16213e;padding:15px;border-radius:8px;min-width:150px;}
.stat h3{margin:0;color:#aaa;font-size:12px;text-transform:uppercase;}
.stat p{margin:5px 0 0;font-size:20px;font-weight:bold;color:#e94560;}
button{padding:10px 20px;margin:5px;border:none;border-radius:5px;cursor:pointer;font-size:16px;}
#startBtn{background:#27ae60;color:white;}
#stopBtn{background:#e74c3c;color:white;}
#resetBtn{background:#2980b9;color:white;}
canvas{background:#16213e;border-radius:8px;margin-top:10px;}
</style>
</head>
<body>
<h1>Stiffness Tester</h1>
<div class='stats'>
<div class='stat'><h3>Force</h3><p id='force'>0.000 N</p></div>
<div class='stat'><h3>Displacement</h3><p id='disp'>0.000 mm</p></div>
<div class='stat'><h3>Stiffness (Load)</h3><p id='stiff_load'>- N/mm</p></div>
<div class='stat'><h3>Stiffness (Unload)</h3><p id='stiff_unload'>- N/mm</p></div>
<div class='stat'><h3>Backlash</h3><p id='backlash'>- mm</p></div>
<div class='stat'><h3>Points</h3><p id='pts'>0</p></div>
</div>
<button id='startBtn' onclick='startCollect()'>Start</button>
<button id='stopBtn' onclick='stopCollect()'>Stop</button>
<button id='resetBtn' onclick='resetData()'>Reset</button>
<canvas id='chart' width='800' height='400'></canvas>
<script>
const ctx = document.getElementById('chart').getContext('2d');
const chart = new Chart(ctx, {
  type: 'scatter',
  data: {
    datasets: [{
      label: 'Force vs Displacement',
      data: [],
      borderColor: '#e94560',
      backgroundColor: 'rgba(233,69,96,0.3)',
      pointRadius: 3,
      showLine: true
    }]
  },
  options: {
    scales: {
      x: {
        title: {display: true, text: 'Displacement (mm)', color: '#eee'},
        ticks: {color: '#eee'},
        grid: {color: '#333'},
        min: -10,
        max: 10
      },
      y: {
        title: {display: true, text: 'Force (N)', color: '#eee'},
        ticks: {color: '#eee'},
        grid: {color: '#333'}
      }
    },
    plugins: {
      legend: {labels: {color: '#eee'}}
    }
  }
});

let collecting = false;
let lastCount = 0;

function startCollect() {
  fetch('/start');
  collecting = true;
  lastCount = 0;
}

function stopCollect() {
  fetch('/stop');
  collecting = false;
}

function resetData() {
  fetch('/reset');
  chart.data.datasets[0].data = [];
  chart.update();
  lastCount = 0;
}

function update() {
  fetch('/data')
    .then(r => r.json())
    .then(d => {
      document.getElementById('force').textContent = d.force.toFixed(3) + ' N';
      document.getElementById('disp').textContent = d.displacement.toFixed(3) + ' mm';
      document.getElementById('pts').textContent = d.count;
      if (d.stiffness_load !== 0) {
        document.getElementById('stiff_load').textContent =
          d.stiffness_load.toFixed(3) + ' N/mm (R²=' + d.r2_load.toFixed(3) + ')';
      }
      if (d.stiffness_unload !== 0) {
        document.getElementById('stiff_unload').textContent =
          d.stiffness_unload.toFixed(3) + ' N/mm (R²=' + d.r2_unload.toFixed(3) + ')';
      }
      if (d.backlash !== 0) {
        document.getElementById('backlash').textContent = d.backlash.toFixed(3) + ' mm';
      }
      if (collecting && d.count > lastCount) {
        fetch('/points?from=' + lastCount)
          .then(r => r.json())
          .then(pts => {
            pts.forEach(p => chart.data.datasets[0].data.push(p));
            chart.update('none');
            lastCount = d.count;
          });
      }
    });
}

setInterval(update, 500);
</script>
</body>
</html>
)rawliteral";