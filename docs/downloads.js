// Fills the install buttons and the downloads page from the GitHub Releases API.
// Without JavaScript, or when the API fails, the static links to the latest release on GitHub stay.
(() => {
  const RELEASES = "https://github.com/Yahiake/LiveWDF/releases";
  const API = "https://api.github.com/repos/Yahiake/LiveWDF/releases?per_page=50";

  // Display order within each OS: installers first, then archives.
  const ASSETS = [
    { re: /-windows-x64-setup\.exe$/, os: "windows", arch: "x64", kind: "exe" },
    { re: /-windows-arm64-setup\.exe$/, os: "windows", arch: "arm64", kind: "exe" },
    { re: /-windows-x64\.zip$/, os: "windows", arch: "x64", kind: "zip" },
    { re: /-windows-arm64\.zip$/, os: "windows", arch: "arm64", kind: "zip" },
    { re: /-macos-arm64\.pkg$/, os: "macos", arch: "arm64", kind: "pkg" },
    { re: /-macos-x86_64\.pkg$/, os: "macos", arch: "x64", kind: "pkg" },
    { re: /-macos-arm64\.zip$/, os: "macos", arch: "arm64", kind: "zip" },
    { re: /-macos-x86_64\.zip$/, os: "macos", arch: "x64", kind: "zip" },
    { re: /-linux-x86_64\.deb$/, os: "linux", arch: "x64", kind: "deb" },
    { re: /\.x86_64\.rpm$/, os: "linux", arch: "x64", kind: "rpm" },
    { re: /-x86_64\.pkg\.tar\.zst$/, os: "linux", arch: "x64", kind: "arch" },
    { re: /-linux-aarch64\.deb$/, os: "linux", arch: "arm64", kind: "deb" },
    { re: /\.aarch64\.rpm$/, os: "linux", arch: "arm64", kind: "rpm" },
    { re: /-linux-armv6\.deb$/, os: "linux", arch: "arm32", kind: "deb" },
    { re: /-linux-x86_64\.zip$/, os: "linux", arch: "x64", kind: "zip" },
    { re: /-linux-aarch64\.zip$/, os: "linux", arch: "arm64", kind: "zip" },
    { re: /-linux-armv6\.zip$/, os: "linux", arch: "arm32", kind: "zip" },
  ];
  const OS_NAMES = { windows: "Windows", macos: "macOS", linux: "Linux and Raspberry Pi" };
  const ARCH_NAMES = {
    windows: { x64: "64-bit", arm64: "ARM 64-bit" },
    macos: { arm64: "Apple Silicon", x64: "Intel" },
    linux: { x64: "64-bit x86", arm64: "ARM 64-bit (Raspberry Pi 4/5)", arm32: "ARM 32-bit (older Raspberry Pi)" },
  };
  const KIND_NAMES = {
    exe: "Installer", pkg: "Installer", deb: "Debian/Ubuntu package (.deb)",
    rpm: "Fedora/openSUSE package (.rpm)", arch: "Arch Linux package", zip: "Zip archive",
  };
  const BUTTON_NAMES = { deb: "Debian/Ubuntu (.deb)", rpm: "Fedora/openSUSE (.rpm)", arch: "Arch Linux", zip: "Linux (zip)" };

  async function detectPlatform() {
    const ua = navigator.userAgent;
    if (/Android|iPhone|iPad|iPod|Mobi/i.test(ua) || (/Macintosh/.test(ua) && navigator.maxTouchPoints > 1)) return null;
    let os = "", arch = "", hints = false;
    try {
      const v = await navigator.userAgentData.getHighEntropyValues(["architecture", "bitness", "platform"]);
      if (navigator.userAgentData.mobile) return null;
      os = { Windows: "windows", macOS: "macos", Linux: "linux" }[v.platform] || "unknown";
      if (v.architecture === "arm") arch = v.bitness === "32" ? "arm32" : "arm64";
      else if (v.architecture === "x86") arch = v.bitness === "32" ? "x86" : "x64";
      hints = Boolean(v.platform);
    } catch { /* no client hints: fall back to the user agent */ }
    if (!hints) {
      const p = `${ua} ${navigator.platform || ""}`;
      if (/Windows/.test(p)) { os = "windows"; arch = /ARM64|aarch64/i.test(p) ? "arm64" : /Win64|WOW64|x64|amd64/i.test(p) ? "x64" : "x86"; }
      else if (/Mac/.test(p)) os = "macos";
      else if (/CrOS/.test(p)) os = "unknown";
      else if (/Linux/.test(p)) {
        os = "linux";
        arch = /x86_64|amd64/i.test(p) ? "x64" : /aarch64|arm64/i.test(p) ? "arm64" : /armv[67]/i.test(p) ? "arm32" : "";
      }
    }
    if (os === "macos") return { os, arch: arch === "x64" ? "x64" : "arm64" };
    if (os === "windows") return arch === "x64" || arch === "arm64" ? { os, arch } : null;
    if (os === "linux" && arch && arch !== "x86") {
      const distro = /Ubuntu|Debian|Raspbian/i.test(ua) ? "deb" : /Fedora|SUSE/i.test(ua) ? "rpm" : "";
      return { os, arch, distro };
    }
    return null;
  }

  function filesOf(release) {
    const files = [];
    for (const asset of release.assets) {
      const i = ASSETS.findIndex((a) => a.re.test(asset.name));
      if (i >= 0) files.push({ ...ASSETS[i], order: i, name: asset.name, url: asset.browser_download_url, size: asset.size });
    }
    return files.sort((a, b) => a.order - b.order);
  }

  // The recommended files for a platform, best first.
  function recommend(platform, files) {
    if (!platform) return [];
    const pick = (arch, kind) => files.find((f) => f.os === platform.os && f.arch === arch && f.kind === kind);
    if (platform.os === "windows") return [pick(platform.arch, "exe")];
    if (platform.os === "macos") return platform.arch === "x64" ? [pick("x64", "pkg"), pick("arm64", "pkg")] : [pick("arm64", "pkg"), pick("x64", "pkg")];
    const kinds = platform.distro ? [platform.distro] : ["deb", "rpm", "arch"];
    const found = kinds.map((k) => pick(platform.arch, k)).filter(Boolean);
    return found.length ? found : [pick(platform.arch, "zip")];
  }

  function buttonLabel(file, platform, first) {
    if (file.os === "windows") return `Download for Windows (${ARCH_NAMES.windows[file.arch]})`;
    if (file.os === "macos") return first ? `Download for macOS (${ARCH_NAMES.macos[file.arch]})` : `${ARCH_NAMES.macos[file.arch]} Mac`;
    const arch = platform.arch === "x64" ? "" : ` · ${platform.arch === "arm64" ? "ARM 64-bit" : "ARM 32-bit"}`;
    return `${first ? "Download for " : ""}${BUTTON_NAMES[file.kind]}${arch}`;
  }

  function el(tag, props, ...children) {
    const node = Object.assign(document.createElement(tag), props);
    node.append(...children);
    return node;
  }
  const dateOf = (release) => new Date(release.published_at).toLocaleDateString("en-GB", { day: "numeric", month: "long", year: "numeric" });
  const sizeOf = (bytes) => `${(bytes / 1048576).toFixed(0)} MB`;

  function fillInstall(box, stable, files, platform) {
    const actions = box.querySelector(".actions");
    const meta = box.querySelector(".install-version");
    const picks = recommend(platform, files).filter(Boolean);
    if (!picks.length) {
      actions.replaceChildren(el("a", { className: "button primary", href: "downloads.html#all", textContent: "Choose a download" }));
      if (meta) meta.textContent = `LiveWDF ${stable.tag_name.replace(/^v/, "")} for Windows, macOS and Linux`;
      return;
    }
    actions.replaceChildren(...picks.map((f, i) => el("a", {
      className: `button ${i ? "secondary" : "primary"}`, href: f.url, textContent: buttonLabel(f, platform, i === 0),
      title: f.name,
    })));
    if (meta) meta.textContent = `LiveWDF ${stable.tag_name.replace(/^v/, "")}, ${stable.prerelease ? "nightly" : "stable"}, ${dateOf(stable)}`;
  }

  function fillAll(box, stable, files) {
    const groups = Object.keys(OS_NAMES).map((os) => {
      const rows = files.filter((f) => f.os === os).map((f) => el("li", {},
        el("a", { href: f.url, textContent: `${KIND_NAMES[f.kind]} · ${ARCH_NAMES[os][f.arch]}` }),
        el("span", { className: "file-meta", textContent: `${f.name} · ${sizeOf(f.size)}` })));
      return el("section", { className: "download-group" }, el("h3", { textContent: OS_NAMES[os] }), el("ul", { className: "file-list" }, ...rows));
    });
    const sums = stable.assets.find((a) => a.name === "SHA256SUMS");
    box.replaceChildren(
      el("p", {}, `LiveWDF ${stable.tag_name.replace(/^v/, "")}, released ${dateOf(stable)}. `,
        el("a", { href: stable.html_url, textContent: "Release notes" })),
      el("div", { className: "download-groups" }, ...groups),
      el("p", {}, sums ? el("a", { href: sums.browser_download_url, textContent: "SHA256SUMS" }) : "", sums ? " lists the checksum of every file." : ""));
    for (const code of document.querySelectorAll("[data-file]")) {
      const [os, arch, kind] = code.dataset.file.split(" ");
      const f = files.find((x) => x.os === os && x.arch === arch && x.kind === kind);
      if (f) code.textContent = code.dataset.url !== undefined ? f.url : f.name;
    }
  }

  function fillVersions(box, releases) {
    const stables = releases.filter((r) => !r.prerelease).slice(1);
    const nightly = releases.find((r) => r.prerelease && (r.tag_name === "nightly" || /^Nightly/i.test(r.name || "")));
    const row = (r, label) => el("li", {},
      el("a", { href: r.html_url, textContent: label }), el("span", { className: "file-meta", textContent: dateOf(r) }));
    const items = [];
    if (nightly) items.push(el("li", {}, el("span", {}, el("a", { href: nightly.html_url, textContent: nightly.name }), " ",
      el("span", { className: "badge", textContent: "Test build" })), el("span", { className: "file-meta", textContent: dateOf(nightly) })));
    items.push(...stables.map((r) => row(r, `LiveWDF ${r.tag_name.replace(/^v/, "")}`)));
    box.replaceChildren(el("ul", { className: "file-list" }, ...items),
      el("p", {}, "Each link opens the release with its downloads and notes. A nightly is built from the latest code for testing and may break. ",
        el("a", { href: RELEASES, textContent: "All releases on GitHub" })));
  }

  async function releases() {
    const cached = sessionStorage.getItem("livewdf-releases");
    if (cached) {
      const { at, data } = JSON.parse(cached);
      if (Date.now() - at < 600000) return data;
    }
    const response = await fetch(API, { headers: { Accept: "application/vnd.github+json" } });
    if (!response.ok) throw new Error(`GitHub API ${response.status}`);
    const data = await response.json();
    sessionStorage.setItem("livewdf-releases", JSON.stringify({ at: Date.now(), data }));
    return data;
  }

  async function main() {
    const installs = document.querySelectorAll("[data-install]");
    const all = document.getElementById("all-files");
    const versions = document.getElementById("version-list");
    try {
      const list = (await releases()).filter((r) => !r.draft);
      let stable = list.find((r) => !r.prerelease);
      if (!stable) throw new Error("no stable release");
      // Until 1.0.5 is published its build is only out as the 1.0.4 nightly; offer that one.
      const upcoming = list.find((r) => r.tag_name === "v1.0.4");
      if (upcoming && stable.tag_name === "v1.0.2") stable = upcoming;
      const files = filesOf(stable);
      const platform = await detectPlatform();
      installs.forEach((box) => fillInstall(box, stable, files, platform));
      if (all) fillAll(all, stable, files);
      if (versions) fillVersions(versions, list);
    } catch {
      const failed = () => el("p", { className: "notice" }, "The release list could not be loaded. Get LiveWDF from ",
        el("a", { href: RELEASES, textContent: "GitHub Releases" }), ".");
      installs.forEach((box) => box.querySelector(".install-version")?.replaceChildren("Opens the latest release on GitHub"));
      if (all) all.replaceChildren(failed());
      if (versions) versions.replaceChildren(failed());
    }
  }
  main();
})();
