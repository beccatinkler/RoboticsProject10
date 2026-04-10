//Import packages
//import java.io.BufferedReader;
import java.io.InputStreamReader;
import lejos.nxt.*;
import lejos.robotics.navigation.*;
import lejos.nxt.Button;
import lejos.nxt.LCD;
import lejos.nxt.Motor;

public class Hill {

	/**
	 * Robot travels from A to letter chosen 
	 * Calculates shortest path using hill climbing algorithm
	 * 
	 * author: Becca Tinkler
	 * 
	 */
	
	// Make coord tree
    static class Node 
    {
        String name;
        int x, y;
        
        // Can't do normal left/right for neighbors
        // since some have 3
        // Make into array instead to hold
        Node[] neighbors;
        int neighborCount = 0;
        
        // Keep track if node has been visited
        boolean visited = false;

        Node(String name, int x, int y) 
        {
            this.name = name;
            this.x = x;
            this.y = y;
            // Make max amt of neighbors for a node
            neighbors = new Node[30]; 
        }
        
        // Add neighbors
        void addNeighbor(Node n)
        {
        	// Make sure count doesn't exceed
        	if (neighborCount < neighbors.length)
        	{
        		neighbors[neighborCount++] = n;
        	}
        }
    }

    // Set up needed variables
    Node root;
    Node[] allNodes;
    int nodeCount = 0;
    Node[] path;
    int pathL;

    DifferentialPilot pilot;
    NavPathController nav;

    // Coord tree
    // NOTE: Increase values given on same scale so
    // its easier to see/reaches tape marks when running
    void coordTree() {
    	Node A = new Node("A", 0, 0);      
        Node B = new Node("B", 10, 20);  
        Node C = new Node("C", 15, 20);  
        Node D = new Node("D", 0, 20);  
        Node E = new Node("E", 0, 30);    
        Node F = new Node("F", 15, 30);  
        Node G = new Node("G", -10, 20);  
        Node H = new Node("H", -10, 10);

        //Store all nodes
        allNodes = new Node[] {A, B, C, D, E, F, G, H};
        nodeCount = allNodes.length;
        
        // Declare root
        root = A;
        
        // Connect nodes
        A.addNeighbor(C);
        A.addNeighbor(B);
        A.addNeighbor(D);
        B.addNeighbor(D);
        C.addNeighbor(F);
        C.addNeighbor(B);
        C.addNeighbor(E);
        D.addNeighbor(E);
        D.addNeighbor(G);
        F.addNeighbor(E);
        G.addNeighbor(E);
        H.addNeighbor(G);
    }
    
    // Distance heuristic 
    double distance(Node a, Node b) 
    { 
    	// Calculates distance between nodes 
    	int dx = a.x - b.x; 
    	int dy = a.y - b.y; 
    	return Math.sqrt(dx * dx + dy * dy); 
    }
    
    // Find node by name 
    Node findNode(String name) 
    {
    	for (int i = 0; i < nodeCount; i++)
    	{
    		if (allNodes[i].name.equals(name))
    		{
    			return allNodes[i];
    		}
    	}
    	return null;
    }
    
    // Hill Climbing Algorithm 
    boolean hillClimb(Node start, Node goal)
    {
    	// If no goal
    	if (goal == null)
    	{
    		return false;
    	}
    	
    	// Set current node and path length
    	Node current = start;
    	pathL = 0;
    	
    	while (current != null)
    	{
    		// Make path + length current
    		path[pathL++] = current;
    		
    		if (current == goal)
    		{
    			return true;
    		}
    		
    		// Change node to visited true
    		current.visited = true;
    		Node best = null;
    		
    		// Keep track of best node to travel to 
    		double bestScore = distance(current,goal);
    		
    		// Check all neighbors
    		for (int i = 0; i < current.neighborCount; i++)
    		{
    			Node n = current.neighbors[i];
    			if (n.visited) continue;
    			double d = distance(n, goal);
    			
    			if (d < bestScore)
    			{
    				best= n;
    				bestScore = d;
    			}
    		}
    		
    		// If stuck
    		if (best == null)
    		{
    			return false;
    		}
    		current = best;
    	}
    	return false;
    }
    
	public static void main(String[] args) 
	{
		// Display program name
    	LCD.drawString("Hill Climb", 0, 0);
    	LCD.drawString("Algorithm", 0, 1);
    						
    	// Wait for button press to start
    	Button.waitForPress();
    	LCD.clear();

        Hill ob = new Hill();
        BufferedReader br = new BufferedReader(new InputStreamReader(System.in));
        // Make tree
        ob.coordTree();
        ob.path = new Node[50];
        
        // Find path from A (root) to user input
        System.out.print("To? ");
        String to = br.readLine();
        Node goal = ob.findNode(to);
        boolean found = ob.hillClimb(ob.root, goal);

        // If target node cannot be found,
        // display message to user and wait
        // for enter to be pressed to end
        if (!found) 
        {
            LCD.clear();
            LCD.drawString("Coordinate not", 0, 0);
            LCD.drawString("found", 0, 1);
            Button.ENTER.waitForPressAndRelease();
            return;
        }

        // Set up differential pilot + navpath
        double diam = 5.6;
		double trackwidth = 16;
		ob.pilot = new DifferentialPilot(diam, trackwidth, Motor.A, Motor.C); 
		ob.nav = new NavPathController(ob.pilot);
        
        // Move on found path
        for (int i = 0; i < ob.pathL; i++) {
            Node n = ob.path[i];

            //Display next target and wait for user to press enter to continue
            LCD.clear();
            LCD.drawString("Next Coord: " + n.name, 0, 0);
            LCD.drawString("X: " + n.x + " Y: " + n.y, 0, 1);
            LCD.drawString("Press ENTER", 0, 3);
            Button.ENTER.waitForPressAndRelease();

            WayPoint wp = new WayPoint(n.x, n.y);
            ob.nav.goTo(wp);
            while(ob.nav.isGoing()) {
                Thread.yield();  // small pause to let CPU breathe
            }
        }
		
        // Display arrived message
        // Wait for button press to end
        LCD.clear();
        LCD.drawString("Arrived", 0, 0);
        LCD.drawString("Press ENTER to", 0, 1);
        LCD.drawString("exit", 0, 2);
        Button.ENTER.waitForPressAndRelease();
	}
}