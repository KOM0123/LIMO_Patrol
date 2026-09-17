const form = document.querySelector('#loginForm');
const password = document.querySelector('#password');
const toggle = document.querySelector('#togglePassword');
toggle.addEventListener('click', () => {
  const show = password.type === 'password';
  password.type = show ? 'text' : 'password';
  toggle.textContent = show ? '숨김' : '표시';
  toggle.setAttribute('aria-label', show ? '비밀번호 숨김' : '비밀번호 표시');
  toggle.setAttribute('aria-pressed', String(show));
});
form.addEventListener('submit', async (event) => {
  event.preventDefault();
  const button = document.querySelector('#submitButton');
  const error = document.querySelector('#loginError');
  button.disabled = true;
  error.textContent = '';
  try {
    const response = await fetch('/api/login', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ username: form.username.value.trim(), password: password.value }),
    });
    if (response.ok) {
      location.replace('/');
      return;
    }
    error.textContent =
      response.status === 429
        ? '로그인 시도가 많습니다. 1분 후 다시 시도해 주세요.'
        : '아이디 또는 비밀번호를 확인해 주세요.';
  } catch (e) {
    error.textContent = '서버에 연결할 수 없습니다. 연결 상태를 확인해 주세요.';
  } finally {
    button.disabled = false;
  }
});
