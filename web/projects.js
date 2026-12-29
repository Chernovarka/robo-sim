import {zipSync,unzipSync,strToU8} from './fflate.js'

const $ = id => document.getElementById(id)
const main = 'main.py'
const valid = name => /^(?:[a-zA-Z_]\w*\/)*[a-zA-Z_]\w*\.py$/.test(name) && name.length <= 120
const shared = name => name.startsWith('lib/')
const maxSize = 512 * 1024
let files, current, localKey, libraryKey, editor, readonly, template
const storage = localStorage
const read = key => JSON.parse(storage.getItem(key) || '{}')

export function pinout(robot, scoop) {
  const buba = robot === 'buba'
  return `# ${robot.toUpperCase()} · учебная Pico

Режим выполняет main.py и ваши модули в Python с частью API MicroPython. Это виртуальная схема. Перед переносом проверьте реальные подключения и драйверы.

## Колёса

GP2 / GP5 — PWM левого и правого мотора, duty_u16 от 0 до 65535.
GP3 / GP6 — направление, 0 вперёд и 1 назад.
GP4 / GP7 — тормоз. Единица включает торможение. Ноль при нулевом PWM даёт выбег.
GP8, GP9 и GP10, GP11 — каналы A и B энкодеров. На оборот приходится 360 фронтов A. На подъёме A единица на B означает задний ход.

## Механизм

GP14 · PWM 50 Гц · ${buba ? (scoop ? 'лопатка' : 'рамка')+' · 1500 мкс при 0 рад, прибавьте 600 мкс на радиан. Угол от −0,75 до '+(scoop ? '0,23' : '0,14')+' рад. Отрицательный угол поднимает механизм. GP15–17 — три светодиода.' : 'вилы · 1000 мкс внизу, 2000 мкс на высоте 16 см.'}
Метод duty_ns() принимает наносекунды. Умножьте микросекунды на 1000.

## Датчики

GP12 / GP13 — линия слева и справа, 1 на чёрном. GP26 / GP27 — те же датчики через ADC, 8000 или 56000.
GP28 — ближний дальномер, read_u16() / 65535 в метрах. Ноль означает отсутствие сигнала.
GP18 / GP19 — Trigger и Echo. Отправьте импульс 10 мкс. Разделите время эха в мкс на 5800 для получения метров.

## Учебная шина I2C(0)

GP20 / GP21 — SDA и SCL. Адрес 0x3C принимает текст UTF-8. Устройство 0x68 возвращает по четыре байта со знаком, младший первым. Разделите число на 1000.
0 — курс, 1 — скорость поворота, 2 — ${buba ? 'угол привода, рад' : 'высота вил, м'}, 3 и 4 — скорости колёс, рад/с.

## Проект

Создавайте файлы кнопкой «+». Модули в lib/ общие для всех заданий на ${robot.toUpperCase()}. Импортируйте их прямо по имени. В циклах управления вызывайте sleep_ms(5). Шаг физики 5 мс.`
}

function starter(robot, title) {
  return `# ${robot.toUpperCase()} · ${title}
# GP2 и GP5 — левый и правый моторы.
# GP14 — ${robot === 'boba' ? 'подъёмник' : 'сервопривод'}.
# Откройте «Распиновка» для остальных выводов.
from machine import Pin, PWM
from time import sleep_ms

left = PWM(Pin(2), freq=1000, duty_u16=0)
right = PWM(Pin(5), freq=1000, duty_u16=0)

# Добавьте управление здесь.
sleep_ms(10)
`
}

function select(name) {
  current = name
  editor.setOption('readOnly',readonly)
  editor.setValue(files[name])
  editor.clearHistory()
  $('filename').textContent = name
  $('tabs').replaceChildren()
  for (const path of Object.keys(files)) {
    const tab = document.createElement('button')
    tab.textContent = path
    tab.classList.toggle('active',name === path)
    tab.onclick = () => select(path)
    $('tabs').append(tab)
  }
  const tab = $('tabs').querySelector('.active')
  $('tabs').scrollLeft += tab.getBoundingClientRect().left - $('tabs').getBoundingClientRect().left
  $('manage').hidden = readonly || name === main
  $('add').hidden = $('import').hidden = readonly
  $('saved').textContent = readonly ? 'Пример' : shared(name) ? 'Общий модуль' : ''
  editor.refresh()
}

function save() {
  try {
    const entries = Object.entries(files)
    const group = flag => JSON.stringify(Object.fromEntries(entries.filter(([path])=>shared(path) === flag)))
    storage.setItem(localKey,group(false))
    storage.setItem(libraryKey,group(true))
    $('saved').textContent = shared(current) ? 'Общий модуль' : 'Сохранено'
  } catch {
    $('saved').textContent = 'Нет места. Скачайте ZIP'
  }
}

export function project() {
  return files
}
export function edit(source) {
  files[current] = source
  save()
}
export function openProject(cm, task, robot, example) {
  editor = cm
  template = starter(robot,task.name)
  readonly = !!example
  localKey = 'pico/'+robot+'/'+task.id
  libraryKey = 'pico-lib/'+robot
  files = example || {[main]:template,...read(localKey),...read(libraryKey)}
  $('template').hidden = readonly || !storage.getItem(localKey)
  select(main)
}
export function restoreMain() {
  files[main] = template
  select(main)
  save()
}
export function copyProject() {
  if (storage.getItem(localKey) && !confirm('Заменить одноимённые файлы в проекте примерами?')) return false
  files = {...read(localKey),...files,...read(libraryKey)}
  save()
  return true
}

function askName(old) {
  const name = prompt('Имя модуля, например motors.py. Для всех заданий этого робота используйте lib/motors.py.',old || 'motors.py')
  if (!name || name === old) return
  if (!valid(name) || name in files) {
    alert('Введите свободное имя с расширением .py. Допустимы латинские буквы, цифры и знак подчёркивания.')
    return
  }
  return name
}
$('add').onclick = () => {
  const name = askName()
  if (!name) return
  files[name] = ''
  select(name)
  save()
  editor.focus()
}
$('manage').onclick = () => {
  $('filetitle').textContent = current
  $('filemenu').showModal()
}
$('rename').onclick = () => {
  const name = askName(current)
  if (!name) return
  if (shared(current) && !confirm('Изменить имя общего модуля для всех заданий этого робота?')) return
  files[name] = files[current]
  delete files[current]
  select(name)
  save()
}
$('remove').onclick = () => {
  if (!confirm('Удалить '+current+(shared(current)?' из всех заданий этого робота':'')+'?')) return
  delete files[current]
  select(main)
  save()
}
$('export').onclick = () => {
  const entries = Object.entries(files).map(([name,code])=>[name,strToU8(code)])
  const blob = new Blob([zipSync(Object.fromEntries(entries))],{type:'application/zip'})
  const link = document.createElement('a')
  link.download = localKey.replaceAll('/','-')+'.zip'
  link.href = URL.createObjectURL(blob)
  link.click()
  setTimeout(()=>URL.revokeObjectURL(link.href),3000)
}
$('import').onclick = () => $('upload').click()
$('upload').onchange = async event => {
  const picked = [...event.target.files]
  event.target.value = ''
  const target = files
  try {
    let size = 0
    const sources = {}
    const decode = new TextDecoder('utf-8',{fatal:true})
    if (picked.reduce((n,f)=>n+f.size,0) > maxSize) throw Error('Размер проекта ограничен 512 КБ.')
    for (const input of picked) {
      const bytes = new Uint8Array(await input.arrayBuffer())
      const entries = input.name.endsWith('.zip') ? unzipSync(bytes,{filter:f=>{
        if (!f.name.endsWith('.py')) return false
        size += f.originalSize
        if (!valid(f.name) || size > maxSize) throw Error('Проверьте имена и размер файлов внутри ZIP.')
        return true
      }}) : {[input.name]:bytes}
      for (const [name,data] of Object.entries(entries)) {
        if (!valid(name) || name in sources) throw Error('Проверьте имя файла '+name)
        sources[name] = decode.decode(data)
      }
    }
    const names = Object.keys(sources)
    if (!names.length) throw Error('В проекте нет файлов Python.')
    if (target !== files || readonly) return
    const warning = names.some(shared) ? ' Файлы lib/ изменятся во всех заданиях этого робота.' : ''
    if (!confirm('Добавить файлы и заменить одноимённые?'+warning+'\n'+names.join('\n'))) return
    Object.assign(files,sources)
    select(main in sources ? main : names[0])
    save()
    $('template').hidden = false
  } catch (error) {
    alert(error.message)
  }
}
