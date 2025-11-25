# Inverse Kinematics — Experiment

## Objectif du projet  
Ce projet Unity met en œuvre plusieurs variantes d’Inverse Kinematics (IK) pour manipuler une chaîne d’articulations :  
- FABRIKChain.cs → implémentation du solveur FABRIK (Forward And Backward Reaching Inverse Kinematics), avec gestion optionnelle des limites angulaires par joint.  
- IKChain.cs → version plus simple basée sur l’algorithme CCD (Cyclic Coordinate Descent).  
- DragAndDrop.cs → composant utilitaire pour permettre le drag & drop de la cible (target) dans la scène, avec un mouvement orbital automatique quand on ne la manipule pas.  

![Gameplay](Assets/Ressources/ArmLookAt.gif)
![Gameplay](Assets/Ressources/Manipulation.gif)

## Notes techniques  
- Les deux solveurs tournent dans LateUpdate afin d’être appliqués après les éventuels mouvements de la caméra ou des entrées utilisateur.  
- Le FABRIKChain est plus stable numériquement et converge plus vite sur les grandes chaînes.  
- Le IKChain est plus intuitif et facile à comprendre, parfait pour illustrer la logique d’alignement progressif vers la cible.  
- Le système de pole permet de garder le coude orienté de façon prédictible.  

## Pistes d’amélioration  
- Ajout de contraintes d’angle plus réalistes (twist / cone limit).  
- Intégration d’un alignement de rotation du dernier joint sur celle du target.  

