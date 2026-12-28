# Browser dependencies

## MuJoCo 4.2.0

The simulator loads the official [Google DeepMind JavaScript bindings](https://github.com/google-deepmind/mujoco/tree/4.2.0/wasm) from [@mujoco/mujoco 4.2.0](https://www.npmjs.com/package/@mujoco/mujoco/v/4.2.0). The single-threaded build runs on GitHub Pages without cross-origin isolation. Serve the two unmodified runtime files from the same directory, with the WebAssembly file served as `application/wasm`.

| File | Size in bytes | SHA-256 |
| --- | ---: | --- |
| `mujoco/mujoco.js` | 171184 | `1568ac2412e411a05a0f769dccefd7dead4bfaf50346bd04d654965a9d4daa14` |
| `mujoco/mujoco.wasm` | 6143410 | `669b7978dacb5b958e9dcacf5fd4b89993538122179dec818dbee8afd436f44a` |

The [release archive](https://registry.npmjs.org/@mujoco/mujoco/-/mujoco-4.2.0.tgz) has npm integrity `sha512-qNtsCHBSppTgkiOwdowduAUfDvF5witRrKwTle3HAT2NI1+tpjFdRc/VuWaZzplfSUDvZ1mmiPfj28xZk/Jy3A==`. Extract the two files from the package root. The [Apache 2.0 license](mujoco/LICENSE) is from the [upstream 4.2.0 release](https://github.com/google-deepmind/mujoco/blob/4.2.0/LICENSE).

## Rendering and typography

- [Three.js 0.181.0](https://www.npmjs.com/package/three/v/0.181.0) includes the core, module, OrbitControls and STLLoader. See the [MIT license](three/LICENSE).
- [Manrope 6.0.0 from Fontsource](https://www.npmjs.com/package/@fontsource-variable/manrope/v/6.0.0) supplies the Latin variable font. See the [SIL Open Font License](manrope/LICENSE).
