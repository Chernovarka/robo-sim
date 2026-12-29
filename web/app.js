import {load, draw, toggleCamera} from './scene.js'

import * as projects from './projects.js'

const $ = id => document.getElementById(id)
const store = localStorage
function theme(light) {
  document.documentElement.classList.toggle('light',light)
  $('theme').textContent = light ? '☾' : '☼'
  $('theme').title = light ? 'Тёмная тема' : 'Светлая тема'
  store.setItem('robosim-theme',light ? 'light' : 'dark')
}
theme(store.getItem('robosim-theme') === 'light')
$('theme').onclick = () => theme(!document.documentElement.classList.contains('light'))

CodeMirror.defineMode('robot-python', config => {
  const python = CodeMirror.getMode(config,'python')
  return {...python, token(stream,state) {
    const style = python.token(stream,state)
    const word = stream.current()
    if (style === 'def' && /class\s+$/.test(stream.string.slice(0,stream.start))) return 'classname'
    if (style === 'keyword' && /^(class|def|True|False|None)$/.test(word)) return 'definition'
    if (word === 'self') return 'self'
    if (['variable','property','builtin'].includes(style) && stream.match(/^\s*\(/,false)) return 'call'
    return style
  }}
})
const editor = CodeMirror.fromTextArea($('code'), {
  mode:'robot-python',theme:'robosim',lineNumbers:true,indentUnit:4,lineWrapping:true,
  extraKeys:{Tab:cm => cm.replaceSelection('    '),'Ctrl-Enter':() => start(false)}
})
const tasks = await fetch('tasks.json').then(r => r.json())
let pico = store.getItem('robosim-mode') === 'pico'
let robot, task, key, author = false, seed = 42, speed = 1
let worker, frames, grade, paused, elapsed, last
const variant = () => task.variants[robot]

function buttons(parent, items, selected, action) {
  parent.replaceChildren()
  for (const [value,name] of items) {
    const button = document.createElement('button')
    button.textContent = name
    button.classList.toggle('active',value === selected)
    button.setAttribute('aria-pressed',String(value === selected))
    button.onclick = () => {
      if (value !== selected) action(value)
    }
    parent.append(button)
  }
}
function setSpeed(value) {
  speed = value
  buttons($('speed'),[.5,1,2,5].map(x=>[x,'×'+x]),speed,setSpeed)
}
setSpeed(1)

function listTasks() {
  const query = $('search').value.toLowerCase().trim()
  const list = $('choices')
  list.replaceChildren()
  for (const demo of [true,false]) {
    const section = document.createDocumentFragment()
    const heading = document.createElement('h3')
    heading.textContent = demo ? 'Демонстрации' : 'Практические задания'
    for (const item of tasks) {
      const models = Object.keys(item.variants).join(' · ').toUpperCase()
      if (item.demo !== demo || !(item.name+' '+models).toLowerCase().includes(query)) continue
      const choice = document.createElement('button')
      const badge = document.createElement('small')
      badge.textContent = models
      choice.append(item.name,badge)
      choice.classList.toggle('active',item === task)
      choice.onclick = () => {
        $('library').close()
        if (item !== task) selectTask(item)
      }
      section.append(choice)
    }
    if (section.childElementCount) list.append(heading,section)
  }
  if (!list.childElementCount) list.textContent = 'Совпадений нет'
  list.scrollTop = 0
}
$('task').onclick = () => {
  $('search').value = ''
  listTasks()
  $('library').showModal()
}
$('search').oninput = listTasks
$('search').onkeydown = event => {
  if (event.key === 'Enter') $('choices').querySelector('button')?.click()
}
document.querySelector('#library button').onclick = () => $('library').close()

function selectTask(item) {
  task = item
  seed = 42
  $('shuffle').hidden = !task.random
  $('task').firstElementChild.textContent = task.name
  const previous = robot || store.getItem('robosim-robot')
  selectRobot(task.variants[previous] ? previous : Object.keys(task.variants)[0])
}
$('basic').onclick = () => setMode(false)
$('pico').onclick = () => setMode(true)
function setMode(enabled) {
  if (pico === enabled) return
  pico = enabled
  store.setItem('robosim-mode',pico ? 'pico' : 'basic')
  author = false
  selectRobot(robot)
}
function selectRobot(id) {
  robot = id
  buttons($('robots'),Object.keys(task.variants).map(id => [id,id.toUpperCase()]),robot,selectRobot)
  store.setItem('robosim-task',task.id)
  store.setItem('robosim-robot',robot)
  key = 'robosim/'+task.id+'/'+robot
  $('pico').classList.toggle('active',pico)
  $('basic').classList.toggle('active',!pico)
  $('files').hidden = !pico
  document.querySelector('.editor').classList.toggle('project',pico)
  $('help').textContent = pico ? 'Распиновка' : 'Команды робота'
  $('language').textContent = pico ? 'Pico · Python' : 'Python'
  $('filename').textContent = 'main.py'
  $('controller').hidden = !pico || !variant().controller
  $('author').hidden = pico ? !variant().pico : !variant().code
  $('author').textContent = task.demo ? 'Пример' : 'Авторское решение'
  showCode(author && !$('author').hidden)
  start(true)
}
function showCode(reference, controller=false) {
  author = reference
  $('mine').classList.toggle('active',!author)
  $('author').classList.toggle('active',author && !controller)
  $('controller').classList.toggle('active',controller)
  $('copy').hidden = !author
  if (pico) {
    projects.openProject(editor,task,robot,author ? (controller ? variant().controller : variant().pico) : null)
    return
  }
  $('template').hidden = author || store.getItem(key) === null
  $('saved').textContent = author ? 'Только чтение' : ''
  editor.setOption('readOnly',author)
  editor.setValue(author ? variant().code : store.getItem(key) ?? variant().template)
  editor.clearHistory()
  editor.refresh()
}
editor.on('change',(_,change) => {
  if (author || change.origin === 'setValue') return
  if (pico) {
    projects.edit(editor.getValue())
    $('template').hidden = false
    return
  }
  store.setItem(key,editor.getValue())
  $('template').hidden = false
  $('saved').textContent = 'Сохранено'
})
$('template').onclick = () => {
  if (!confirm('Вернуть шаблон? Сохранённая программа для этого задания и робота будет заменена.')) return
  if (pico) return projects.restoreMain()
  store.removeItem(key)
  showCode(false)
}
$('mine').onclick = () => showCode(false)
$('author').onclick = () => showCode(true)
$('controller').onclick = () => {
  showCode(true,true)
  graph = true
  showGraphs()
}
$('copy').onclick = () => {
  if (pico) {
    if (projects.copyProject()) showCode(false)
    return
  }
  if (store.getItem(key) && !confirm('Заменить сохранённую программу этим примером?')) return
  store.setItem(key,variant().code)
  showCode(false)
}
function details(text) {
  const article = document.querySelector('article')
  article.replaceChildren()
  for (const part of text.split(/\n\s*\n/)) {
    const el = document.createElement(part.startsWith('#') ? 'h3' : 'p')
    el.textContent = part.replace(/^#+ |\*\*|`/g,'')
    article.append(el)
  }
  $('details').showModal()
  $('details').scrollTop = 0
}
$('info').onclick = () => details(task.description)
$('close').onclick = () => $('details').close()
$('help').onclick = () => {
  if (pico) return details(projects.pinout(robot,variant().scoop))
  const [title,...summary] = variant().template.split('\n\n')[0].replace(/^# /gm,'').split('\n')
  details('# '+title+'\n\n'+summary.filter(line=>!line.startsWith('robot.read(')).join('\n')+'\n\nТренажёр вызывает step каждые 0,05 с. Команда действует до следующей. Для движения назад укажите отрицательную скорость в м/с. Положительная скорость поворота направляет робота влево.\n\n## Все датчики\n\n'+
    Object.keys(variant().sensors).map(k=>'robot.read("'+k+'") — '+(fields[k]?.[0] ?? k)).join('\n')+
    '\n\nЭнкодер даёт 360 отсчётов за оборот. Если цель вне рабочего диапазона дальномера, вернётся None. Углы указаны в радианах.')
}
$('camera').onclick = () => {
  $('camera').textContent = toggleCamera() ? 'Общий вид' : 'К роботу'
}
$('shuffle').onclick = () => {
  seed++
  start(true)
}
$('reset').onclick = () => start(true)
$('run').onclick = () => start(false)
$('stop').onclick = () => stop('Остановлено')
$('pause').onclick = () => {
  paused = !paused
  $('pause').textContent = paused ? 'Продолжить' : 'Пауза'
  $('status').textContent = paused ? 'Пауза' : 'Заезд'
}

const fields = {
  'time':['Время, с',2], 'orientation.yaw':['Курс, рад',2],
  'orientation.turn_rate':['Поворот, рад/с',2], 'distance.front':['Впереди, м',3],
  'distance.near':['ИК, м',3], 'line.left':['Линия слева'], 'line.right':['Линия справа'],
  'encoder.left':['Энкодер Л',0], 'encoder.right':['Энкодер П',0],
  'wheel.left_speed':['Левое, рад/с',2], 'wheel.right_speed':['Правое, рад/с',2],
  'lift.height':['Вилы, м',3], 'servo.angle':['Привод, рад',2]
}
let sensors
let history = []
let graph = false
const plots = [...$('plots').querySelectorAll('div')]
for (const plot of plots) {
  plot.insertAdjacentHTML('beforeend',`<svg viewBox="0 0 400 84" preserveAspectRatio="none" aria-hidden="true">
    <path d="M0 42 H400 M100 0V84 M200 0V84 M300 0V84" stroke="var(--edge)"/>
    <line y1="0" y2="84" stroke="var(--muted)" visibility="hidden"/>
    <polyline stroke="var(--accent)"/><polyline stroke="var(--right)"/>
  </svg>`)
  const svg = plot.querySelector('svg')
  svg.onpointermove = event => {
    const rect = svg.getBoundingClientRect()
    const fraction = Math.max(0, Math.min(1, (event.clientX - rect.left) / rect.width))
    readGraph(Math.round(fraction * (history.length - 1)))
  }
  svg.onpointerleave = () => readGraph(history.length - 1)
}
function showGraphs() {
  $('chart').hidden = !pico
  $('plots').hidden = !(pico && graph)
  $('sensors').hidden = !$('plots').hidden
  $('chart').textContent = graph ? 'Датчики' : 'Графики'
  if (graph && pico) renderGraphs()
}
$('chart').onclick = () => {
  graph = !graph
  showGraphs()
}
function readGraph(index) {
  const sample = history[index]
  $('graphTime').textContent = sample ? sample.time.toFixed(2)+' с' : '0 с'
  plots.forEach((plot,i)=>{
    const line = plot.querySelector('line')
    line.setAttribute('visibility',sample && index < history.length - 1 ? 'visible' : 'hidden')
    const x = index * 400 / Math.max(1,history.length - 1)
    line.setAttribute('x1',x)
    line.setAttribute('x2',x)
    plot.querySelector('output').textContent = sample ? 'Л '+fixed(sample.values[i][0],1)+'   П '+fixed(sample.values[i][1],1) : '—'
  })
}
function renderGraphs() {
  readGraph(history.length - 1)
  plots.forEach((plot,i)=>{
    const traces = plot.querySelectorAll('polyline')
    traces.forEach((trace,j)=>{
      const scale = i === 0 ? .4 : 3.3
      trace.setAttribute('points',history.map((sample,k)=>Math.round(k*4000/Math.max(1,history.length-1))/10+','+(42-scale*sample.values[i][j]).toFixed(2)).join(' '))
    })
  })
}
function remember({pwm,readings}) {
  if (!pwm || history.at(-1)?.time === readings.time_s) return
  history.push({time:readings.time_s,values:[pwm.map(n=>n*100),[readings.left_wheel_rad_s,readings.right_wheel_rad_s]]})
}
function resetPanel() {
  history = []
  showGraphs()
  $('sensors').replaceChildren()
  $('leds').hidden = !variant().leds
  sensors = Object.entries(variant().sensors).map(([name,field]) => {
    const row = document.createElement('div')
    const output = document.createElement('span')
    const [label,precision] = fields[name] ?? [name,2]
    if (!pico) row.title = 'robot.read("'+name+'")'
    row.append(label,output)
    $('sensors').append(row)
    return {field,output,precision}
  })
  updatePanel({})
}
function fixed(value,precision) {
  const number = value.toFixed(precision)
  return Number(number) === 0 ? (0).toFixed(precision) : number
}
function updatePanel({display,leds,readings}) {
  $('display').textContent = display || '—'
  Array.from($('leds').children).forEach((lamp,i) => lamp.classList.toggle('on',!!leds?.[i]))
  for (const {field,output,precision} of sensors) {
    const value = readings?.[field]
    output.textContent = value == null ? '—' : typeof value === 'boolean' ? (value?'Да':'Нет') : fixed(value,precision)
  }
}
function stop(status) {
  worker?.terminate()
  worker = null
  frames = []
  grade = null
  $('status').textContent = status
  $('stop').disabled = $('pause').disabled = true
}
function fail(message) {
  stop('Ошибка')
  $('log').textContent = message.split('    at new_error')[0]
}
function start(preview) {
  stop('Загрузка…')
  resetPanel()
  if (preview) $('camera').textContent = 'К роботу'
  $('camera').disabled = true
  $('stop').disabled = false
  $('pause').textContent = 'Пауза'
  $('result').textContent = preview ? 'Консоль' : author ? document.querySelector('.editor nav .active').textContent : 'Программа'
  $('log').textContent = preview ? task.description.split('\n\n')[1] : ''
  paused = false
  elapsed = 0
  document.querySelector('time').textContent = variant().duration+' с'
  const current = new Worker('./worker.js',{type:'module'})
  worker = current
  current.onerror = e => {
    if (worker === current) fail(e.message || 'Не удалось загрузить симулятор')
  }
  current.onmessage = ({data}) => {
    if (worker !== current) return
    if (data.error) return fail(data.error)
    if (data.objects) load(data.objects,preview,data.lamps)
    if (data.log && $('log').textContent.length < 8000) $('log').textContent += data.log+'\n'
    if (data.positions) {
      if (data.time === 0) {
        remember(data.panel)
        draw(data)
        updatePanel(data.panel)
        $('camera').disabled = false
        if (preview) return stop('Готово')
        $('status').textContent = 'Заезд'
        $('pause').disabled = false
      } else frames.push(data)
    }
    if (data.grade) grade = data.grade
  }
  const project = pico && !preview ? projects.project() : null
  current.postMessage({task,robot,project,code:preview ? variant().template : editor.getValue(),seed})
}
function tick(now) {
  requestAnimationFrame(tick)
  const dt = Math.min(.1,(now-(last ?? now))/1000)
  last = now
  if (paused || !worker) return
  if (frames.length) {
    elapsed += dt*speed
    let next
    while (frames.length && frames[0].time <= elapsed) {
      next = frames.shift()
      remember(next.panel)
    }
    if (next) {
      if (pico && graph) renderGraphs()
      draw(next)
      updatePanel(next.panel)
      document.querySelector('time').textContent = next.time.toFixed(1)+' / '+variant().duration+' с'
    }
  }
  if (grade && !frames.length) {
    $('result').textContent += (grade.success ? ' · Выполнено' : ' · Не выполнено')+' · Баллы: '+grade.score
    $('log').textContent = Object.entries(grade.checks || {}).map(checkLabel).join('    ')+'\n'+$('log').textContent
    document.querySelector('.output').scrollTop = 0
    stop('Финиш')
  }
}
requestAnimationFrame(tick)
selectTask(tasks.find(t => t.id === store.getItem('robosim-task')) ?? tasks[0])
function checkLabel([key, value]) {
  const labels = {
    stay_near_start:'Поворот на месте', arc_distance:'Путь по дуге',
    finish_in_zone:'Зелёная зона', left_encoder_ticks:'Левый энкодер', right_encoder_ticks:'Правый энкодер',
    yaw_rad:'Направление', ultrasonic_m:'Дистанция', first_mark:'Первая полоса', second_mark:'Вторая полоса',
    screen_text:'Ответ', range_display:'Расстояние на экране', stationary:'На месте',
    lift_m:'Высота вил', servo_rad:'Угол рамки', led_sequence:'Сигналы',
    beyond_70:'Рубеж 70 см', control_visits:'Контрольные точки', start_departed:'Выезд со старта',
    cross_gate:'Проезд ворот', pause:'Пауза', turn_180:'Разворот', unload_forks:'Разгрузка вил',
    startup_leds:'Индикация на старте', line_found:'Линия обнаружена', tower_state:'Состояние башни',
    push_cube:'Доставка кубика', towers_untouched:'Сохранность башен', final_indication:'Индикация на финише',
    cargo_untouched:'Сохранность груза', return_to_start:'Возврат на старт', moved:'Перемещение',
    stop:'Остановка', finish_zone:'Финишная зона', final:'Финиш', robot_stopped:'Остановка',
    pushed_singles:'Одиночные кубики', finish:'Финиш', crossing:'Пересечение',
    finish_stopped:'Остановка на финише', reverse_parking:'Парковка задним ходом',
    stops:'Остановки', start:'Старт', box_answer:'Ответ', position:'Положение',
    start_pose:'Стартовое положение', servo_operated:'Работа привода', correct_start:'Старт',
    stopped:'Остановка', marker:'Метка', deliver_1:'Первый груз', deliver_2:'Второй груз', deliver_3:'Третий груз'
  }
  const list = Array.isArray(value)
  const ok = list ? value.every(Boolean) : value
  return (ok?'✓ ':'✗ ')+(labels[key] || key)+(list?' '+value.filter(Boolean).length+'/'+value.length:'')
}
