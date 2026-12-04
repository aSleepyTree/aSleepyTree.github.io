const english = new URLSearchParams(location.search).get('lang') === 'en';

export function localText(chinese, translation) {
  return english ? translation : chinese;
}

export function localUrl(href, useEnglish = english) {
  const url = new URL(href, location.href);
  if (useEnglish) url.searchParams.set('lang', 'en');
  else url.searchParams.delete('lang');
  return url.href;
}

export function localizePage() {
  document.documentElement.lang = localText('zh-CN', 'en');
  if (!english) {
    for (const node of document.querySelectorAll('[data-zh]')) node.textContent = node.dataset.zh;
    for (const node of document.querySelectorAll('[data-zh-aria-label]')) {
      node.setAttribute('aria-label', node.dataset.zhAriaLabel);
    }
  }
  for (const link of document.querySelectorAll('a[href]')) {
    if (link.hasAttribute('data-language-switch')) {
      link.href = localUrl(location.href, !english);
      link.textContent = localText('English', '简体中文');
    } else if (link.origin === location.origin && !link.hash) {
      link.href = localUrl(link.href);
    }
  }
}
