const grid = document.querySelector('#snapshotGrid'),
  emptyState = document.querySelector('#emptyState'),
  captureButton = document.querySelector('#captureButton'),
  toast = document.querySelector('#toast'),
  brandMenuButton = document.querySelector('#brandMenuButton'),
  brandMenu = document.querySelector('#brandMenu'),
  imageViewer = document.querySelector('#imageViewer'),
  viewerImage = document.querySelector('#viewerImage'),
  viewerCaption = document.querySelector('#viewerCaption'),
  selectAllButton = document.querySelector('#selectAllButton'),
  deleteSelectedButton = document.querySelector('#deleteSelectedButton'),
  deleteAllButton = document.querySelector('#deleteAllButton'),
  deleteConfirm = document.querySelector('#deleteConfirm');
const selected = new Set();
let entries = [],
  isAdmin = false,
  confirmResolver = null;
function notify(title, detail) {
  toast.querySelector('b').textContent = title;
  toast.querySelector('small').textContent = detail;
  toast.classList.add('show');
  clearTimeout(notify.timer);
  notify.timer = setTimeout(() => toast.classList.remove('show'), 2600);
}
function formatSize(bytes) {
  return bytes < 1048576 ? `${Math.round(bytes / 1024)} KB` : `${(bytes / 1048576).toFixed(1)} MB`;
}
function updateSelection() {
  const allSelected = entries.length > 0 && selected.size === entries.length;
  deleteSelectedButton.textContent = `선택 삭제 (${selected.size})`;
  deleteSelectedButton.disabled = selected.size === 0;
  selectAllButton.querySelector('.select-label').textContent = allSelected
    ? '선택 해제'
    : '전체 선택';
  selectAllButton.classList.toggle('active', allSelected);
  selectAllButton.setAttribute('aria-pressed', String(allSelected));
  selectAllButton.disabled = entries.length === 0;
}
function askDelete(message) {
  document.querySelector('#deleteConfirmMessage').textContent = message;
  deleteConfirm.classList.add('open');
  deleteConfirm.setAttribute('aria-hidden', 'false');
  document.querySelector('#cancelDeleteButton').focus();
  return new Promise((resolve) => {
    confirmResolver = resolve;
  });
}
function closeDeleteConfirm(answer) {
  deleteConfirm.classList.remove('open');
  deleteConfirm.setAttribute('aria-hidden', 'true');
  if (confirmResolver) confirmResolver(answer);
  confirmResolver = null;
}
async function deleteSnapshots(payload, message) {
  if (!isAdmin || !(await askDelete(message))) return;
  try {
    const response = await fetch('/api/snapshots', {
      method: 'DELETE',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    const result = await response.json();
    if (response.status === 401) {
      location.replace('/login.html');
      return;
    }
    if (!response.ok) throw new Error(result.error);
    notify('삭제 완료', `${result.count}개의 사진과 DB 기록을 삭제했습니다.`);
    selected.clear();
    await loadSnapshots();
  } catch (error) {
    notify('삭제 실패', error.message || '서버 연결을 확인해주세요.');
  }
}
async function loadSnapshots() {
  try {
    const response = await fetch('/api/snapshots', { cache: 'no-store' });
    if (response.status === 401) {
      location.replace('/login.html');
      return;
    }
    if (!response.ok) throw new Error();
    ({ entries = [] } = await response.json());
    selected.clear();
    grid.replaceChildren();
    entries.forEach((entry) => {
      const card = document.createElement('article');
      card.className = 'snapshot-card';
      if (isAdmin) {
        const picker = document.createElement('label'),
          checkbox = document.createElement('input');
        picker.className = 'snapshot-picker';
        checkbox.type = 'checkbox';
        checkbox.setAttribute('aria-label', `${entry.filename} 선택`);
        checkbox.addEventListener('change', () => {
          checkbox.checked ? selected.add(entry.filename) : selected.delete(entry.filename);
          card.classList.toggle('selected', checkbox.checked);
          updateSelection();
        });
        picker.append(checkbox, document.createTextNode(' 선택'));
        card.appendChild(picker);
      }
      const link = document.createElement('a');
      link.href = entry.url;
      link.addEventListener('click', (event) => {
        event.preventDefault();
        viewerImage.src = entry.url;
        viewerCaption.textContent = entry.filename.replace('.jpg', '');
        imageViewer.classList.add('open');
        imageViewer.setAttribute('aria-hidden', 'false');
        document.body.classList.add('viewer-open');
        document.querySelector('#closeViewer').focus();
      });
      const image = document.createElement('img');
      image.src = entry.url;
      image.alt = `${entry.filename} 블랙박스 사진`;
      image.loading = 'lazy';
      link.appendChild(image);
      const meta = document.createElement('div'),
        info = document.createElement('span'),
        name = document.createElement('b'),
        size = document.createElement('small');
      meta.className = 'snapshot-meta';
      name.textContent = entry.filename.replace('.jpg', '');
      size.textContent = `JPEG · ${formatSize(entry.size)}`;
      info.append(name, size);
      meta.appendChild(info);
      if (isAdmin) {
        const remove = document.createElement('button');
        remove.className = 'card-delete';
        remove.type = 'button';
        remove.textContent = '삭제';
        remove.addEventListener('click', () =>
          deleteSnapshots(
            { filenames: [entry.filename] },
            `${entry.filename} 사진 1개를 삭제합니다.`,
          ),
        );
        meta.appendChild(remove);
      }
      card.append(link, meta);
      grid.appendChild(card);
    });
    emptyState.classList.toggle('show', !entries.length);
    document.querySelector('#photoCount').textContent = `${entries.length} RECORDS`;
    deleteAllButton.disabled = entries.length === 0;
    updateSelection();
  } catch (error) {
    notify('사진 목록 오류', '서버 연결을 확인해주세요.');
  }
}
captureButton.addEventListener('click', async () => {
  captureButton.disabled = true;
  try {
    const response = await fetch('/api/snapshot', { method: 'POST' }),
      result = await response.json();
    if (!response.ok) throw new Error(result.error);
    notify('사진 기록 완료', result.filename);
    await loadSnapshots();
  } catch (error) {
    notify('사진 기록 실패', '수신 중인 카메라 영상이 없습니다.');
  } finally {
    captureButton.disabled = false;
  }
});
selectAllButton.addEventListener('click', () => {
  const select = selected.size !== entries.length;
  selected.clear();
  if (select) entries.forEach((entry) => selected.add(entry.filename));
  grid.querySelectorAll('.snapshot-picker input').forEach((input) => {
    input.checked = select;
  });
  grid
    .querySelectorAll('.snapshot-card')
    .forEach((card) => card.classList.toggle('selected', select));
  updateSelection();
});
deleteSelectedButton.addEventListener('click', () =>
  deleteSnapshots({ filenames: [...selected] }, `선택한 사진 ${selected.size}개를 삭제합니다.`),
);
deleteAllButton.addEventListener('click', () =>
  deleteSnapshots({ all: true }, `저장된 사진 ${entries.length}개를 모두 삭제합니다.`),
);
document
  .querySelector('#cancelDeleteButton')
  .addEventListener('click', () => closeDeleteConfirm(false));
document
  .querySelector('#confirmDeleteButton')
  .addEventListener('click', () => closeDeleteConfirm(true));
deleteConfirm.addEventListener('click', (event) => {
  if (event.target === deleteConfirm) closeDeleteConfirm(false);
});
document.querySelector('#refreshButton').addEventListener('click', loadSnapshots);
function closeViewer() {
  imageViewer.classList.remove('open');
  imageViewer.setAttribute('aria-hidden', 'true');
  document.body.classList.remove('viewer-open');
  viewerImage.removeAttribute('src');
}
document.querySelector('#closeViewer').addEventListener('click', closeViewer);
imageViewer.addEventListener('click', (event) => {
  if (event.target === imageViewer) closeViewer();
});
document.addEventListener('keydown', (event) => {
  if (event.key !== 'Escape') return;
  if (deleteConfirm.classList.contains('open')) closeDeleteConfirm(false);
  else if (imageViewer.classList.contains('open')) closeViewer();
});
brandMenuButton.addEventListener('click', (event) => {
  event.stopPropagation();
  const open = brandMenu.classList.toggle('open');
  brandMenuButton.setAttribute('aria-expanded', String(open));
});
document.addEventListener('click', (event) => {
  if (!brandMenu.contains(event.target)) {
    brandMenu.classList.remove('open');
    brandMenuButton.setAttribute('aria-expanded', 'false');
  }
});
async function start() {
  try {
    const response = await fetch('/api/me', { cache: 'no-store' });
    if (response.status === 401) {
      location.replace('/login.html');
      return;
    }
    const account = await response.json();
    isAdmin = response.ok && account.role === 'admin';
    document.querySelectorAll('.admin-only').forEach((element) => {
      element.hidden = !isAdmin;
    });
    await loadSnapshots();
  } catch (error) {
    notify('사용자 확인 오류', '다시 로그인해주세요.');
  }
}
start();
