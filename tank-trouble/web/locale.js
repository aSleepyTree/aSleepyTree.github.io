const english = new URLSearchParams(location.search).get('lang') === 'en';

export function localText(chinese, translation) {
  return english ? translation : chinese;
}

export function localUrl(href, useEnglish = english) {
  const url = new URL(href, location.href);
  url.searchParams.set('lang', useEnglish ? 'en' : 'zh');
  return url.href;
}

export function localizePage() {
  document.documentElement.lang = localText('zh-CN', 'en');
  const attribute = localText('data-zh', 'data-en');
  for (const node of document.querySelectorAll(`[${attribute}]`)) {
    node.textContent = node.getAttribute(attribute);
  }
  for (const node of document.querySelectorAll(`[${attribute}-aria-label]`)) {
    node.setAttribute('aria-label', node.getAttribute(`${attribute}-aria-label`));
  }
  for (const link of document.querySelectorAll('a[href]')) {
    if (link.hasAttribute('data-language-switch')) {
      link.href = localUrl(location.href, !english);
      link.textContent = localText('English', '简体中文');
    } else if (english && link.dataset.enHref) {
      link.href = link.dataset.enHref;
    } else if (link.origin === location.origin && !link.hash) {
      link.href = localUrl(link.href);
    }
  }
}
