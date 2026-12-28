import * as THREE from "three"

const release = (object: THREE.Object3D) => object.traverse((o) => {
    if (o instanceof THREE.InstancedMesh) o.dispose()
    if (o instanceof THREE.Mesh || o instanceof THREE.Line || o instanceof THREE.Points) {
        o.geometry.dispose()
        for (const m of [o.material].flat()) m.dispose()
    }
})

// 새 물체를 그리기 전에 같은 재질을 모두 버리면 shader가 화면마다 다시 compile된다. 그래서 다음 화면을 그린 뒤에 버린다.
export const discard = (object: THREE.Object3D) => {
    object.removeFromParent()
    setTimeout(() => release(object), 50)
}
