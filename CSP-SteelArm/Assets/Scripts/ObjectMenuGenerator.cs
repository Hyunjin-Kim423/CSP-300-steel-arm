using UnityEngine;

// Opens the object action menu (ActionMenu) for the selected object. Only one menu is open at a time:
// opening a new one plays the closing animation of the previous one.
// (The old prefab-based RadialMenu is no longer used.)
public class ObjectMenuGenerator : MonoBehaviour
{
    public static ObjectMenuGenerator _instance;

    ActionMenu current;

    void Awake()
    {
        if (_instance == null)
            _instance = this;
        else
            Destroy(gameObject);
    }

    // Closes the open menu (with its animation), if any.
    public void CloseCurrent()
    {
        if (current != null)
            current.Close();
        current = null;
    }

    public void Open(MenuTarget target)
    {
        if (current != null)
            current.Close(); // destroys itself after its closing animation
        // Not parented: the menu positions itself in world space, and a parent's scale would change its size.
        current = ActionMenu.Create(target);
    }
}
