(() => {
  const $ = selector => document.querySelector(selector);
  const strip = $(".films");
  const clips = [...strip.querySelectorAll(".clip")];
  const dialog = $("#video-dialog");
  const video = $("#dialog-video");
  const description = $("#dialog-video-description");
  const title = $("#dialog-video-title");
  const items = [...strip.children];
  const count = items.length;
  let playing = 0;
  let scrollTarget = null;

  function visibleRange() {
    const stride = items[1].offsetLeft - items[0].offsetLeft;
    const first = Math.round(strip.scrollLeft / stride);
    const perPage = Math.round(strip.clientWidth / stride);
    return { stride, first, perPage };
  }
  function updateCounter() {
    const { first, perPage } = visibleRange();
    const start = first + 1;
    const end = Math.min(count, first + perPage);
    $("#clip-page").textContent = (start === end ? start : start + "–" + end) + " / " + count;
  }
  function shift(step) {
    const { stride, first, perPage } = visibleRange();
    const last = count - perPage;
    const target = (scrollTarget ?? first) + step;
    scrollTarget = target < 0 ? last : target > last ? 0 : target;
    strip.scrollTo({ left: scrollTarget * stride });
    updateCounter();
  }
  strip.addEventListener("scroll", updateCounter, { passive: true });
  strip.addEventListener("scrollend", () => { scrollTarget = null; });
  strip.addEventListener("pointerdown", () => { scrollTarget = null; });
  new ResizeObserver(() => { scrollTarget = null; updateCounter(); }).observe(strip);
  $("#showcase-prev").addEventListener("click", () => shift(-1));
  $("#showcase-next").addEventListener("click", () => shift(1));
  strip.addEventListener("keydown", event => {
    if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
    event.preventDefault();
    const i = clips.indexOf(event.target) + (event.key === "ArrowLeft" ? -1 : 1);
    clips[(i + count) % count].focus();
  });

  function playAt(index) {
    playing = (index + count) % count;
    const clip = clips[playing];
    title.textContent = clip.querySelector("strong").textContent;
    description.textContent = clip.querySelector(".clip-description").textContent;
    if (!dialog.open) dialog.showModal();
    video.poster = clip.querySelector("img").src;
    video.src = clip.dataset.src;
    video.play().catch(error => {
      if (error.name === "NotAllowedError") description.textContent = "Press play to start this video.";
    });
  }
  video.addEventListener("error", () => {
    if (!dialog.open || !video.hasAttribute("src")) return;
    const link = document.createElement("a");
    link.href = clips[playing].dataset.src;
    link.textContent = "Open the MP4 file";
    description.replaceChildren("Playback unavailable. ", link);
  });
  clips.forEach((clip, i) => clip.addEventListener("click", () => playAt(i)));
  $("#watch-overview").addEventListener("click", () => playAt(0));
  $("#dialog-next").addEventListener("click", () => playAt(playing + 1));
  $("#dialog-prev").addEventListener("click", () => playAt(playing - 1));
  dialog.addEventListener("close", () => {
    video.pause();
    video.removeAttribute("src");
    video.load();
  });
})();
