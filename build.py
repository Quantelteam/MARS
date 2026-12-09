import re
core=open('core.js').read().replace("if (typeof module !== 'undefined') module.exports = { createSim, stepSim, runTrial, THEORY };","")
mesh=open('rover_mesh.js').read()
page=open('page.html').read().replace('/*__CORE__*/',core+'\n'+mesh).replace('<script>/* rack is filled by the main script */</script>\n','')
open('rover_simulator.html','w').write(page)
t=page.replace('https://cdn.jsdelivr.net/npm/three@0.187.0/','/node_modules/three/').replace('https://cdn.jsdelivr.net/npm/@dimforge/rapier3d-compat@0.21.0/','/node_modules/@dimforge/rapier3d-compat/')
t=re.sub(r'<link rel="stylesheet" href="https://fonts[^>]*>','',t)
open('test.html','w').write(t)
print(len(page.splitlines()),'lines')
