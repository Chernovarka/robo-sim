import {load, draw, home} from './scene.js'

const $ = id => document.getElementById(id)
const editor = CodeMirror.fromTextArea($('code'), {
  mode:'python', theme:'material-darker', lineNumbers:true, indentUnit:4,
  extraKeys:{Tab:cm => cm.replaceSelection('    '), 'Ctrl-Enter':() => start(false)}
})
const tasks = await fetch('tasks.json').then(r => r.json())
let task, key, author = false, worker, frames, grade, paused, elapsed, last
const robot = $('robot')
const variant = () => task.variants[robot.value]
for (const t of tasks) $('task').add(new Option(t.name,t.id))
const recent = localStorage.getItem('robosim-task')
$('task').value = tasks.some(t => t.id === recent) ? recent : 'cube_delivery_single'

function selectTask() {
  task = tasks.find(t => t.id === $('task').value)
  const previous = robot.value || localStorage.getItem('robosim-robot')
  robot.replaceChildren(...Object.keys(task.variants).map(id => new Option(id.toUpperCase(),id)))
  if (task.variants[previous]) robot.value = previous
  selectRobot()
}
function selectRobot() {
  localStorage.setItem('robosim-task',task.id)
  localStorage.setItem('robosim-robot',robot.value)
  key = 'robosim/'+task.id+'/'+robot.value
  showCode(author)
  start(true)
}
function showCode(reference) {
  author = reference
  $('mine').classList.toggle('active',!author)
  $('author').classList.toggle('active',author)
  $('copy').hidden = !author
  $('saved').textContent = author ? 'Только чтение' : ''
  editor.setOption('readOnly',author)
  editor.setValue(author ? variant().code : localStorage.getItem(key) ?? task.template)
}
editor.on('change',(_,change) => {
  if (author || change.origin === 'setValue') return
  localStorage.setItem(key,editor.getValue())
  $('saved').textContent = 'Сохранено в браузере'
})
$('mine').onclick = () => showCode(false)
$('author').onclick = () => showCode(true)
$('copy').onclick = () => {
  if (localStorage.getItem(key) && !confirm('Заменить сохранённый код авторским решением?')) return
  localStorage.setItem(key,variant().code)
  showCode(false)
}
$('task').onchange = selectTask
robot.onchange = selectRobot
$('info').onclick = () => {
  const article = document.querySelector('article')
  article.replaceChildren()
  for (const part of task.description.split(/\n\s*\n/)) {
    const el = document.createElement(part.startsWith('#') ? 'h3' : 'p')
    el.textContent = part.replace(/^#+ |\*\*|`/g,'')
    article.append(el)
  }
  document.querySelector('dialog').showModal()
}
$('close').onclick = () => document.querySelector('dialog').close()
$('home').onclick = home
$('seed').onchange = $('reset').onclick = () => start(true)
$('run').onclick = () => start(false)
$('stop').onclick = () => stop('Остановлено')
$('pause').onclick = () => {
  paused = !paused
  $('pause').textContent = paused ? 'Продолжить' : 'Пауза'
  $('status').textContent = paused ? 'Пауза' : 'Заезд'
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
  $('stop').disabled = false
  $('pause').textContent = 'Пауза'
  $('result').textContent = preview ? 'Консоль' : author ? 'Авторское решение' : 'Мой код'
  $('log').textContent = preview ? 'Выберите программу и нажмите «Запустить». Для поворота камеры перетащите сцену мышью.' : ''
  paused = false
  elapsed = 0
  document.querySelector('time').textContent = variant().duration+' с'
  worker = new Worker('./worker.js',{type:'module'})
  worker.onerror = e => fail(e.message || 'Не удалось загрузить симулятор')
  worker.onmessage = ({data}) => {
    if (data.error) return fail(data.error)
    if (data.objects) load(data.objects,preview)
    if (data.log && $('log').textContent.length < 8000) $('log').textContent += data.log+'\n'
    if (data.positions) {
      if (data.time === 0) {
        draw(data)
        if (preview) return stop('Готово')
        $('status').textContent = 'Заезд'
        $('pause').disabled = false
      } else frames.push(data)
    }
    if (data.grade) grade = {...data.grade, display:data.display, leds:data.leds}
  }
  worker.postMessage({task,robot:robot.value,preview,code:preview ? task.template : editor.getValue(),
                      seed:Math.trunc(Number($('seed').value)) || 0})
}
function tick(now) {
  requestAnimationFrame(tick)
  const dt = Math.min(.1,(now-(last ?? now))/1000)
  last = now
  if (paused || !worker) return
  if (frames.length) {
    elapsed += dt*Number($('speed').value)
    let next
    while (frames.length && frames[0].time <= elapsed) next = frames.shift()
    if (next) {
      draw(next)
      document.querySelector('time').textContent = next.time.toFixed(1)+' / '+variant().duration+' с'
    }
  }
  if (grade && !frames.length) {
    $('result').textContent += (grade.success ? ' · Выполнено' : ' · Не выполнено')+' · Баллы: '+grade.score
    if (grade.display) $('log').textContent += 'Экран робота: '+grade.display+'\n'
    if (grade.leds && grade.expected_final_leds) {
      $('log').textContent += 'Индикаторы: '+grade.leds.map(on => on?'●':'○').join(' ')+'\n'
    }
    $('log').textContent += Object.entries(grade.checks || {}).map(checkLabel).join('    ')
    stop('Финиш')
  }
}
requestAnimationFrame(tick)
selectTask()

function checkLabel([key, value]) {
  const labels = {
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
