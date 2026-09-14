const clock = document.querySelector('#clock');

function updateClock() {
  clock.textContent = new Intl.DateTimeFormat('ko-KR', {
    hour: '2-digit', minute: '2-digit', hour12: false
  }).format(new Date());
}

updateClock();
setInterval(updateClock, 1000);
